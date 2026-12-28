use mt1809_cdd::{
    huffman::HuffmanCodec,
    lz77::{decode_subblock, PresetDictIndex, SUBBLOCK_RAW_SIZE},
    IndexEntry, Mode,
};
use std::fs::{self, OpenOptions};
use std::io::Write;

const ROM_SIZE: usize = 0x10_0000;
const MAIN_INDEX: usize = 0xb04c;
const HUFFMAN: usize = 0xbecc;
const FIRST_DATA: usize = 0xc2b8;
const MAIN_END_FIELD: usize = 0xb020;
const WS_START: usize = 0xdc000;
const WS_END_FIELD: usize = 0xb024;
const WS_INDEX: usize = WS_START + 32;
const FIRST_WS_DATA: usize = 0xdc2e0;
const MAIN_ENTRIES: usize = 376;
const TOTAL_ENTRIES: usize = 464;
const DICT_SIZE: usize = 20 * SUBBLOCK_RAW_SIZE;

fn read_end(image: &[u8], offset: usize) -> usize {
    u32::from_be_bytes(image[offset..offset + 4].try_into().unwrap()) as usize
}

fn read_entries(image: &[u8]) -> Result<Vec<IndexEntry>, String> {
    if image.len() != ROM_SIZE
        || &image[0xb02c..0xb030] != b"CDD\x09"
        || &image[WS_START..WS_START + 32] != &image[0xb02c..0xb04c]
    {
        return Err("unsupported image layout".into());
    }
    let entries: Vec<_> = image[MAIN_INDEX..HUFFMAN]
        .chunks_exact(8)
        .map(IndexEntry::from_bytes)
        .collect();
    if entries.len() != TOTAL_ENTRIES
        || image[MAIN_INDEX + MAIN_ENTRIES * 8..HUFFMAN] != image[WS_INDEX..FIRST_WS_DATA]
    {
        return Err("index lengths or mirrors differ".into());
    }

    for (region, mut cursor, end, limit) in [
        (
            &entries[..MAIN_ENTRIES],
            FIRST_DATA,
            read_end(image, MAIN_END_FIELD),
            WS_START,
        ),
        (
            &entries[MAIN_ENTRIES..],
            FIRST_WS_DATA,
            read_end(image, WS_END_FIELD),
            0xef000,
        ),
    ] {
        if end > limit {
            return Err("compressed region exceeds its partition".into());
        }
        for entry in region {
            if entry.addr as usize != cursor || entry.lens.contains(&0) {
                return Err("unexpected compressed page layout".into());
            }
            cursor += entry
                .lens
                .iter()
                .map(|&len| usize::from(len))
                .sum::<usize>();
            if cursor > end {
                return Err("compressed page extends beyond its partition".into());
            }
        }
        if cursor != end {
            return Err("index and partition end disagree".into());
        }
    }
    Ok(entries)
}

fn decode(image: &[u8], entries: &[IndexEntry], huffman: &HuffmanCodec) -> Result<Vec<u8>, String> {
    let mut raw = Vec::with_capacity(TOTAL_ENTRIES * 4 * SUBBLOCK_RAW_SIZE);
    for (index, entry) in entries.iter().enumerate() {
        let mut offset = entry.addr as usize;
        for (page, &length) in entry.lens.iter().enumerate() {
            let length = usize::from(length);
            let block = index * 4 + page;
            let dictionary = if raw.len() < DICT_SIZE {
                &[][..]
            } else {
                &raw[..DICT_SIZE]
            };
            let decoded = decode_subblock(
                &image[offset..offset + length],
                block,
                huffman,
                dictionary,
                true,
            )?;
            raw.extend_from_slice(&decoded);
            offset += length;
        }
    }
    Ok(raw)
}

// The two groups below have exactly their original combined encoded sizes.
// Keep the original table offsets outside each group and use no padding.
fn fixed_snapshot_mode(block: usize) -> Option<Mode> {
    match block {
        69 => Some(Mode::Compat),
        70 | 110..=111 | 115..=133 | 135..=141 => Some(Mode::Compact),
        _ => None,
    }
}

fn pack(original: &[u8], edited: &[u8], fixed: bool) -> Result<(Vec<u8>, usize), String> {
    let entries = read_entries(original)?;
    let huffman = HuffmanCodec::from_table_bytes(&original[HUFFMAN..FIRST_DATA])?;
    let baseline = decode(original, &entries, &huffman)?;
    let main_len = MAIN_ENTRIES * 4 * SUBBLOCK_RAW_SIZE;
    if edited.len() != baseline.len()
        || edited[..DICT_SIZE] != baseline[..DICT_SIZE]
        || edited[main_len..] != baseline[main_len..]
    {
        return Err("only application edits outside the preset dictionary are supported".into());
    }

    let dictionary = PresetDictIndex::new(&baseline[..DICT_SIZE]);
    let mut image = original.to_vec();
    let mut cursor = FIRST_DATA;
    let original_end = read_end(original, MAIN_END_FIELD);
    let mut changed = 0;
    for (index, entry) in entries[..MAIN_ENTRIES].iter().enumerate() {
        let mut new_entry = IndexEntry {
            addr: cursor as u32,
            lens: entry.lens,
        };
        let mut old_offset = entry.addr as usize;
        for (page, &old_length) in entry.lens.iter().enumerate() {
            let old_length = usize::from(old_length);
            let block = index * 4 + page;
            let start = block * SUBBLOCK_RAW_SIZE;
            let range = start..start + SUBBLOCK_RAW_SIZE;
            let is_changed = edited[range.clone()] != baseline[range.clone()];
            if fixed && is_changed && !matches!(block, 69 | 111) {
                return Err("fixed snapshot layout supports decoded blocks 69 and 111 only".into());
            }
            changed += usize::from(is_changed);
            let mode = if fixed {
                fixed_snapshot_mode(block)
            } else {
                is_changed.then_some(Mode::Compat)
            };
            let encoded;
            let data = if let Some(mode) = mode {
                encoded = dictionary.encode_subblock(&edited[range], block, &huffman, mode)?;
                &encoded
            } else {
                let in_repacked_window = (69..71).contains(&block) || (110..142).contains(&block);
                if fixed && !in_repacked_window && cursor != old_offset {
                    return Err("fixed snapshot moved an unchanged compressed block".into());
                }
                &original[old_offset..old_offset + old_length]
            };
            old_offset += old_length;
            let next = cursor + data.len();
            if next > WS_START
                || (next > original_end
                    && original[cursor.max(original_end)..next]
                        .iter()
                        .any(|&v| v != 0xff))
            {
                return Err("repacked application does not fit in unused space".into());
            }
            image[cursor..next].copy_from_slice(data);
            new_entry.lens[page] = data.len() as u16;
            cursor = next;
        }
        let offset = MAIN_INDEX + index * 8;
        image[offset..offset + 8].copy_from_slice(&new_entry.to_bytes());
    }
    if fixed && (changed != 2 || cursor != original_end) {
        return Err("fixed snapshot requires both edits and the original application end".into());
    }
    if cursor < original_end {
        image[cursor..original_end].fill(0xff);
    }
    image[MAIN_END_FIELD..MAIN_END_FIELD + 4].copy_from_slice(&(cursor as u32).to_be_bytes());

    let repacked_entries = read_entries(&image)?;
    if decode(&image, &repacked_entries, &huffman)? != edited
        || image[..0xb000] != original[..0xb000]
        || image[WS_START..] != original[WS_START..]
        || (changed == 0 && image != original)
    {
        return Err("offline byte verification failed".into());
    }
    Ok((image, changed))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args: Vec<_> = std::env::args_os().skip(1).collect();
    if let [flag, original, output] = args.as_slice() {
        if flag == "--decode" {
            let image = fs::read(original)?;
            let entries = read_entries(&image)?;
            let huffman = HuffmanCodec::from_table_bytes(&image[HUFFMAN..FIRST_DATA])?;
            let decoded = decode(&image, &entries, &huffman)?;
            OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(output)?
                .write_all(&decoded)?;
            println!("Decoded {} CRC-checked sub-blocks.", TOTAL_ENTRIES * 4);
            return Ok(());
        }
    }
    let fixed = args
        .first()
        .is_some_and(|arg| arg == "--fixed-snapshot-layout");
    if fixed {
        args.remove(0);
    }
    let [original, edited, output] = args.as_slice() else {
        return Err("usage: a814-cdd [--fixed-snapshot-layout] ORIGINAL_FLASH EDITED_DECODED OFFLINE_OUTPUT".into());
    };
    let original = fs::read(original)?;
    let edited = fs::read(edited)?;
    let (image, changed) = pack(&original, &edited, fixed)?;
    OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(output)?
        .write_all(&image)?;
    println!(
        "{changed} modified pages, {} CRC-checked pages. Offline image only.",
        TOTAL_ENTRIES * 4
    );
    Ok(())
}
