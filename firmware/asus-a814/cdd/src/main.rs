use mt1887_cdd::{
    decompress_firmware, recompress_with_policy, subblock_ranges, BlockMode, RAW_SIZE,
    SUBBLOCK_RAW_SIZE,
};
use std::fs::{self, OpenOptions};
use std::io::Write;

const BOOT_END: usize = 0xb000;
const WS_START: usize = 0xdc000;
const SNAPSHOT_SECTORS: [usize; 7] = [0xb000, 0x16000, 0x1c000, 0x1d000, 0x1e000, 0x1f000, 0x20000];

// These two groups retain their original combined lengths without padding.
fn snapshot_mode(block: usize) -> BlockMode {
    match block {
        69 => BlockMode::Compat,
        70 | 110..=111 | 115..=133 | 135..=141 => BlockMode::Compact,
        _ => BlockMode::A814,
    }
}

fn check_snapshot_layout(original: &[u8], image: &[u8]) -> Result<(), String> {
    let before = subblock_ranges(original)?;
    let after = subblock_ranges(image)?;
    for (n, (old, new)) in before.iter().zip(&after).enumerate() {
        if !matches!(n,69..=70 | 110..=141)
            && (old != new || original[old.clone()] != image[new.clone()])
        {
            return Err(format!("snapshot moved or changed unrelated block {n}"));
        }
    }
    let sectors: Vec<_> = original
        .chunks(4096)
        .zip(image.chunks(4096))
        .enumerate()
        .filter_map(|(i, (old, new))| (old != new).then_some(i * 4096))
        .collect();
    if sectors != SNAPSHOT_SECTORS {
        return Err("snapshot differs from the qualified seven-sector layout".into());
    }
    Ok(())
}

fn pack(original: &[u8], edited: &[u8], fixed: bool) -> Result<(Vec<u8>, usize), String> {
    let baseline = decompress_firmware(original)?;
    if edited.len() != baseline.len() {
        return Err("unexpected decoded size".into());
    }
    let changes: Vec<_> = baseline
        .chunks(SUBBLOCK_RAW_SIZE)
        .zip(edited.chunks(SUBBLOCK_RAW_SIZE))
        .enumerate()
        .filter_map(|(i, (a, b))| (a != b).then_some(i))
        .collect();
    if changes.iter().any(|n| !(20..376 * 4).contains(n)) {
        return Err("only application edits outside the preset dictionary are supported".into());
    }
    if fixed && changes != [69, 111] {
        return Err("fixed snapshot requires edits to blocks 69 and 111 only".into());
    }
    let image = recompress_with_policy(original, edited, |n| {
        if fixed {
            snapshot_mode(n)
        } else if changes.binary_search(&n).is_ok() {
            BlockMode::Compat
        } else {
            BlockMode::A814
        }
    })?;
    if image[..BOOT_END] != original[..BOOT_END]
        || image[WS_START..] != original[WS_START..]
        || (changes.is_empty() && image != original)
    {
        return Err("offline byte verification failed".into());
    }
    if fixed {
        check_snapshot_layout(original, &image)?;
    }
    Ok((image, changes.len()))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args: Vec<_> = std::env::args_os().skip(1).collect();
    if let [flag, original, output] = args.as_slice() {
        if flag == "--decode" {
            let image = fs::read(original)?;
            let decoded = decompress_firmware(&image)?;
            OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(output)?
                .write_all(&decoded)?;
            println!(
                "Decoded {} CRC-checked sub-blocks.",
                RAW_SIZE / SUBBLOCK_RAW_SIZE
            );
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
        RAW_SIZE / SUBBLOCK_RAW_SIZE
    );
    Ok(())
}
