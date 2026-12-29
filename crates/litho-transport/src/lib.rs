//! [1. 接口区] 光驱底层传输与调试接口抽象。
//!
//! 职责：
//! - 屏蔽 OS 差异（Windows SPTI / Linux SG_IO）
//! - 抽象不同芯片/固件版本的 Vendor CDB 指令差异（如 MT1809 `0xF1`/`0xF3` 家族）
//! - 不包含具体业务算法或高级伺服状态机

pub mod mock;
pub mod mt1809;
#[cfg(target_os = "linux")]
mod sg_io;
#[cfg(windows)]
pub mod spti;

use thiserror::Error;

pub use mt1809::{
    ATOMIC_TELEMETRY_LEN, AtomicTelemetryPacket, CUSTOM_FW_MAGIC_TAIL, DRAM_WAVEFORM_RECORD_LEN,
    DVD_ECC_BLOCK_SECTORS, DVD_SECTOR_BYTES, DebugCdbProfile, DramRecordSummary,
    DramWaveformSample, LABELFLASH_MAIN_CHANNEL_BYTES, LABELFLASH_MAX_WRITE_SECTORS,
    LABELFLASH_MODE_PAGE_CODE, LABELFLASH_MODE_PARAM_LEN, LABELFLASH_REQUIRES_CIRC,
    LABELFLASH_SECTOR_BYTES, LABELFLASH_SUBCHANNEL_BYTES, LabelFlashDrawMode, LabelFlashModePage2D,
    LutConfigAck, MMIO_4000_DUMP_LEN, MT1809_RAW_PSN_MAGIC, Mt1809Protocol, OPTICAL_SCAN_FRAME_LEN,
    OpticalFeedback, OpticalScanSample, SERVO_DSP_PAGE_DUMP_LEN,
};
#[cfg(target_os = "linux")]
pub use sg_io::SgIoTransport;
#[cfg(windows)]
pub use spti::SptiTransport;

#[derive(Debug, Error)]
pub enum TransportError {
    #[error("SCSI command failed: status=0x{status:02X}, sense={sk:02X}/{asc:02X}/{ascq:02X}")]
    ScsiSense { status: u8, sk: u8, asc: u8, ascq: u8 },
    #[error("I/O error: {0}")]
    Io(String),
}

pub type Result<T> = std::result::Result<T, TransportError>;

/// 底层 SCSI 块/命令传输抽象（SPTI / SG_IO / 离线回放 Mock 均可实现）。
pub trait ScsiTransport: Send {
    fn no_data(&mut self, cdb: &[u8], timeout_s: u32) -> Result<()>;
    fn data_in(&mut self, cdb: &[u8], len: usize, timeout_s: u32) -> Result<Vec<u8>>;
    fn data_out(&mut self, cdb: &[u8], payload: &[u8], timeout_s: u32) -> Result<()>;
}

/// 芯片底层内存/MMIO 调试接口抽象（快速兼容同系芯片但 Vendor Opcode/CDB 布局不同的光驱）。
pub trait DebugMemoryBus: Send {
    fn read_mem8(&mut self, addr: u16) -> Result<u8>;
    fn write_mem8(&mut self, addr: u16, val: u8) -> Result<()>;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mock::MockScsiTransport;

    #[test]
    fn mt1809_f1_read_and_write_cdb_exact_bytes() {
        let mock = MockScsiTransport::from_queue([
            Ok(vec![0x00, 0x00, 0x00, 0xC6]), // read_mem8(0x5700) -> 0xC6
            Ok(vec![]),                       // write_mem8(0x8A27, 0x00)
        ]);
        let mut proto = Mt1809Protocol::new(mock);

        assert_eq!(proto.read_mem8(0x5700).unwrap(), 0xC6);
        proto.write_mem8(0x8A27, 0x00).unwrap();

        let hist = proto.transport().history();
        assert_eq!(hist.len(), 2);
        assert_eq!(
            hist[0].cdb,
            vec![0xF1, 0x02, 0x00, 0x00, 0x57, 0x00, 0x01, 0, 0, 0, 0, 0]
        );
        assert_eq!(hist[0].expected_read_len, 4);
        assert_eq!(
            hist[1].cdb,
            vec![0xF1, 0x01, 0x00, 0x00, 0x8A, 0x27, 0, 0, 0, 0x00, 0, 0]
        );
    }

    #[test]
    fn asus_a814_xdata_uses_verified_ten_byte_commands() {
        let mock = MockScsiTransport::from_queue([Ok(vec![0, 0, 0, 0x10]), Ok(vec![])]);
        let mut proto = Mt1809Protocol::with_profile(mock, DebugCdbProfile::ASUS_A814);

        assert_eq!(proto.read_mem8(0x40d0).unwrap(), 0x10);
        proto.write_mem8(0x482e, 3).unwrap();
        let history = proto.transport().history();
        assert_eq!(history[0].cdb, [0xf1, 0x02, 0, 0, 0x40, 0xd0, 1, 0, 0, 0]);
        assert_eq!(history[0].expected_read_len, 4);
        assert_eq!(history[1].cdb, [0xf1, 0x01, 0, 0, 0x48, 0x2e, 0, 0, 0, 3]);
    }

    #[test]
    fn custom_cdb_profile_blocks_f3_0f_safety_guard() {
        let dangerous = DebugCdbProfile {
            read_opcode: 0xF3,
            read_subcmd: 0x0F,
            ..DebugCdbProfile::MT1809
        };
        let mock = MockScsiTransport::from_queue([Ok(vec![0, 0, 0, 0])]);
        let mut proto = Mt1809Protocol::with_profile(mock, dangerous);
        let err = proto.read_mem8(0x0000).unwrap_err();
        assert!(err.to_string().contains("0xF3 0x0F"));
        assert!(proto.transport().history().is_empty());
    }

    #[test]
    fn f3_0c_and_f3_0e_commands_encode_and_parse() {
        let mut scan_frame = vec![0u8; 16];
        scan_frame[0] = 0x00;
        scan_frame[1..4].copy_from_slice(&[0x03, 0x12, 0x34]); // LBA
        scan_frame[4..6].copy_from_slice(&0x0012u16.to_be_bytes()); // PIE
        scan_frame[6..8].copy_from_slice(&0x0003u16.to_be_bytes()); // PIF
        scan_frame[8..10].copy_from_slice(&0x0001u16.to_be_bytes()); // POE
        scan_frame[10..12].copy_from_slice(&0x01A4u16.to_be_bytes()); // Jitter

        let mock = MockScsiTransport::from_queue([
            Ok(vec![]),                                // enable_scan
            Ok(vec![]),                                // seek_psn
            Ok(vec![0x00, 0x00, 0x04, 0xD2]),          // optical feedback = 1234
            Ok(scan_frame),                            // 0xF3 0x0E 0x00
            Ok(vec![0xAA; MMIO_4000_DUMP_LEN]),        // 0xF3 0x0E 0x04
            Ok(vec![0x55; SERVO_DSP_PAGE_DUMP_LEN]),   // 0xF3 0x0E 0x05
            Ok(vec![]),                                // disable_scan
        ]);
        let mut proto = Mt1809Protocol::new(mock);

        proto.f3_0c_enable_scan().unwrap();
        proto.f3_0c_seek_psn(0x03_1234, true).unwrap();
        let fb = proto.f3_0c_read_optical_feedback().unwrap();
        assert_eq!(fb.value, 0x04D2);

        let sample = proto.f3_0e_optical_scan(false).unwrap();
        assert_eq!(
            sample,
            OpticalScanSample {
                lba: 0x03_1234,
                pie: 0x0012,
                pif: 0x0003,
                poe: 0x0001,
                jitter: 0x01A4,
                status_byte: 0x00,
            }
        );
        assert_eq!(proto.f3_0e_dump_mmio_4000().unwrap().len(), 768);
        assert_eq!(proto.f3_0e_dump_servo_dsp_page().unwrap().len(), 256);
        proto.f3_0c_disable_scan().unwrap();

        let hist = proto.transport().history();
        assert_eq!(hist[0].cdb[..3], [0xF3, 0x0C, 0x00]);
        assert_eq!(hist[1].cdb[..7], [0xF3, 0x0C, 0x07, 0x03, 0x12, 0x34, 0x01]);
        assert_eq!(hist[2].cdb[..3], [0xF3, 0x0C, 0x2A]);
        assert_eq!(hist[3].cdb[..3], [0xF3, 0x0E, 0x00]);
        assert_eq!(hist[4].cdb[..3], [0xF3, 0x0E, 0x04]);
        assert_eq!(hist[5].cdb[..3], [0xF3, 0x0E, 0x05]);
        assert_eq!(hist[6].cdb[..3], [0xF3, 0x0C, 0x01]);
    }

    #[test]
    fn dram_dma_and_raw_psn_tg_cdb_encoding_and_guards() {
        let block_bytes = DVD_SECTOR_BYTES * DVD_ECC_BLOCK_SECTORS as usize;
        let write_payload = vec![0x5Au8; block_bytes];
        let read_payload = vec![0xA5u8; DVD_SECTOR_BYTES * 2];

        let mock = MockScsiTransport::from_queue([
            Ok(vec![]),                       // f1_05_write_dram
            Ok(vec![0xDE, 0xAD, 0xBE, 0xEF]), // f1_06_read_dram
            Ok(vec![]),                       // raw_psn_write12
            Ok(read_payload.clone()),         // raw_psn_read12
        ]);
        let mut proto = Mt1809Protocol::new(mock);

        // 非法参数必须在发包前被拒绝
        assert!(proto.raw_psn_write12(0x02_4001, &write_payload).is_err());
        assert!(proto.raw_psn_write12(0x02_4000, &[0u8; 2048]).is_err());
        assert!(proto.f1_05_write_dram(0x0100_0000, &[1, 2]).is_err());
        assert!(proto.transport().history().is_empty());

        proto
            .f1_05_write_dram(0x15_8FC0, &[0x11, 0x22, 0x33, 0x44])
            .unwrap();
        let dram = proto.f1_06_read_dram(0x15_8FC0, 4).unwrap();
        assert_eq!(dram, vec![0xDE, 0xAD, 0xBE, 0xEF]);

        proto.raw_psn_write12(0x02_4000, &write_payload).unwrap();
        let rd = proto.raw_psn_read12(0x02_4000, 2).unwrap();
        assert_eq!(rd, read_payload);

        let hist = proto.transport().history();
        assert_eq!(hist.len(), 4);
        assert_eq!(
            hist[0].cdb,
            vec![0xF1, 0x05, 0x00, 0x15, 0x8F, 0xC0, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00]
        );
        assert_eq!(
            hist[1].cdb,
            vec![0xF1, 0x06, 0x00, 0x15, 0x8F, 0xC0, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00]
        );
        assert_eq!(
            hist[2].cdb,
            vec![0xAA, 0x00, 0x00, 0x02, 0x40, 0x00, 0x00, 0x00, 0x00, 0x10, 0x74, 0x47]
        );
        assert_eq!(
            hist[3].cdb,
            vec![0xA8, 0x00, 0x00, 0x02, 0x40, 0x00, 0x00, 0x00, 0x00, 0x02, 0x74, 0x47]
        );
    }

    #[test]
    fn milestone2_custom_fw_commands_encode_and_parse() {
        let mut telem = vec![0u8; ATOMIC_TELEMETRY_LEN];
        telem[0..3].copy_from_slice(&[0x03, 0x00, 0x10]); // LPP PSN
        telem[3..5].copy_from_slice(&0x1234u16.to_be_bytes()); // Timer14
        telem[5..7].copy_from_slice(&0x07D0u16.to_be_bytes()); // FG
        telem[7] = 0x82; // MMIO[0x5503]
        telem[10..12].copy_from_slice(&0x0456u16.to_be_bytes()); // SBAD
        telem[19] = CUSTOM_FW_MAGIC_TAIL;

        let mock = MockScsiTransport::from_queue([
            Ok(telem),
            Ok(vec![0xE1, 0x01, 0x00, 0x04, 0x00, 0x10, 0x00, 0xA5]),
            Ok(vec![0x01, 0x02, 0x03, 0x04]),
            Ok(vec![0x11, 0x22, 0x33, 0x44]),
            Ok(vec![0xE4, 0x09, 0x10, 0xA5]),
        ]);
        let mut proto = Mt1809Protocol::new(mock);

        // 非法参数拦截
        assert!(proto.f1_e1_dram_record(0, 0x08_0000, 0, 0).is_err());
        assert!(proto.f1_e2_bulk_read_mem(0x8FF0, 1).is_err());
        assert!(proto.f1_e2_bulk_read_dsp(0xC2, 0).is_err());
        assert!(proto.f1_e2_bulk_read_dsp(0xC2, 128).is_err());
        assert!(proto.transport().history().is_empty());

        let pkt = proto.f1_e0_atomic_telemetry(0x01).unwrap();
        assert_eq!(pkt.lpp_psn, 0x03_0010);
        assert_eq!(pkt.timer14, 0x1234);
        assert_eq!(pkt.fg_period, 0x07D0);
        assert_eq!(pkt.mmio_5503, 0x82);
        assert_eq!(pkt.sbad_dc, 0x0456);

        let rec = proto.f1_e1_dram_record(0x01, 0x08_0000, 4, 2).unwrap();
        assert_eq!(rec.sample_count, 4);
        assert_eq!(rec.last_psn_lo, 0x10);

        let mem = proto.f1_e2_bulk_read_mem(0x8FF0, 4).unwrap();
        assert_eq!(mem, vec![0x01, 0x02, 0x03, 0x04]);

        let dsp = proto.f1_e2_bulk_read_dsp(0xC2, 2).unwrap();
        assert_eq!(dsp, vec![0x1122, 0x3344]);

        let ack = proto
            .f1_e4_configure_power_lut(true, 0x08_0000, 0x0500, 16)
            .unwrap();
        assert_eq!(ack, LutConfigAck { m2_flags: 0x09, rows: 16 });

        let hist = proto.transport().history();
        assert_eq!(hist[0].cdb, vec![0xF1, 0xE0, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(
            hist[1].cdb,
            vec![0xF1, 0xE1, 0x01, 0x08, 0x00, 0x00, 0x00, 0x04, 0x02, 0, 0, 0]
        );
        assert_eq!(
            hist[2].cdb,
            vec![0xF1, 0xE2, 0x00, 0x00, 0x8F, 0xF0, 0x04, 0, 0, 0, 0, 0]
        );
        assert_eq!(
            hist[3].cdb,
            vec![0xF1, 0xE2, 0x01, 0x00, 0x00, 0xC2, 0x02, 0, 0, 0, 0, 0]
        );
        assert_eq!(
            hist[4].cdb,
            vec![0xF1, 0xE4, 0x01, 0x08, 0x00, 0x00, 0x05, 0x00, 0x10, 0, 0, 0]
        );
    }

    #[test]
    fn labelflash_mode_select_and_write12_cdb_exact_bytes() {
        let mock = MockScsiTransport::from_queue([Ok(vec![]), Ok(vec![]), Ok(vec![])]);
        let mut proto = Mt1809Protocol::new(mock);

        proto.mode_select_labelflash(true).unwrap();
        let raw_bits = vec![0xAAu8; DVD_SECTOR_BYTES * 2];
        proto.labelflash_write12(0x0000_0010, &raw_bits).unwrap();
        proto.mode_select_labelflash(false).unwrap();

        assert!(proto.labelflash_write12(0, &[0xAAu8; 100]).is_err());

        let hist = proto.transport().history();
        assert_eq!(hist.len(), 3);
        assert_eq!(
            hist[0].cdb,
            vec![0x55, 0x10, 0, 0, 0, 0, 0, 0x00, 0xC8, 0, 0, 0]
        );
        assert_eq!(hist[0].payload.len(), LABELFLASH_MODE_PARAM_LEN);
        assert_eq!(hist[0].payload[0x08], LABELFLASH_MODE_PAGE_CODE);
        assert_eq!(hist[0].payload[0x09], 0xBE);
        assert_eq!(hist[0].payload[0x10], 0x01);

        assert_eq!(
            hist[1].cdb,
            vec![0xAA, 0x00, 0, 0, 0, 0x10, 0, 0, 0, 2, 0x00, 0x00]
        );
        assert_eq!(hist[1].payload.len(), DVD_SECTOR_BYTES * 2);
        assert_eq!(hist[2].payload[0x10], 0x00);
    }

    #[test]
    fn labelflash_mode_sense_mutate_and_raw2448_cdb() {
        // 构造仿真 MODE SENSE(10) Page 0x2D 响应（8 B Header + 192 B Page = 200 B）
        let mut resp = vec![0u8; 200];
        resp[8] = 0x2D;
        resp[9] = 0xBE; // 190 B body
        resp[8 + 0x09] = 0x06; // DVD DiscT@2 + LabelFlash
        resp[8 + 0x0A] = 0x02; // 2 draw modes
        resp[8 + 0x24..8 + 0x28].copy_from_slice(&[0x05, 0xDC, 0x00, 0x01]); // 1500/1 RPM
        resp[8 + 0x2A..8 + 0x2E].copy_from_slice(&[0x00, 0x28, 0x00, 0x01]); // 40/1 um
        resp[8 + 0x34..8 + 0x36].copy_from_slice(&[0x00, 0x02]); // ring_step_div = 2
        // Draw mode 1 at offset 0x54 + 12 = 0x60
        resp[8 + 0x60..8 + 0x68].copy_from_slice(&[0x07, 0xD0, 0x00, 0x01, 0x00, 0x14, 0x00, 0x01]);

        let mock = MockScsiTransport::from_queue([Ok(resp), Ok(vec![]), Ok(vec![]), Ok(vec![])]);
        let mut proto = Mt1809Protocol::new(mock);

        let page = proto.mode_sense_labelflash().unwrap();
        assert!(page.supports_dvd_disctattoo());
        assert!(page.supports_labelflash());
        assert_eq!(page.ring_step_div, 2);
        assert_eq!(page.draw_modes.len(), 2);
        assert!((page.draw_modes[1].rpm() - 2000.0).abs() < 1e-9);

        let payload = page
            .build_mode_select_payload(true, 60, Some(1), false)
            .unwrap();
        assert_eq!(payload.len(), 200);
        assert_eq!(&payload[8 + 0x02..8 + 0x06], &[0x43, 0x01, 0x40, 0x7F]);
        assert_eq!(payload[8 + 0x08], 0x01);
        assert_eq!(&payload[8 + 0x24..8 + 0x28], &[0x07, 0xD0, 0x00, 0x01]);
        assert_eq!(&payload[8 + 0x4C..8 + 0x4E], &60u16.to_be_bytes());

        proto.prevent_medium_removal(true).unwrap();
        proto.mode_select_labelflash_raw(&payload).unwrap();
        let raw_2448 = vec![0x54u8; LABELFLASH_SECTOR_BYTES * 2];
        proto
            .labelflash_write12_raw2448(0x0003_0000, &raw_2448)
            .unwrap();

        // 超出 26 扇区上限或非 2448 对齐必须被拒绝
        let too_big = vec![0u8; LABELFLASH_SECTOR_BYTES * (LABELFLASH_MAX_WRITE_SECTORS + 1)];
        assert!(proto.labelflash_write12_raw2448(0x0003_0000, &too_big).is_err());
        assert!(proto.labelflash_write12_raw2448(0x0003_0000, &[0u8; 2048]).is_err());

        let hist = proto.transport().history();
        assert_eq!(hist.len(), 4);
        assert_eq!(hist[0].cdb, vec![0x5A, 0x08, 0x2D, 0, 0, 0, 0, 0x01, 0x00, 0]);
        assert_eq!(hist[1].cdb, vec![0x1E, 0, 0, 0, 1, 0]);
        assert_eq!(
            hist[3].cdb,
            vec![0xAA, 0x00, 0x00, 0x03, 0x00, 0x00, 0, 0, 0, 2, 0x00, 0x00]
        );
        assert_eq!(hist[3].payload.len(), LABELFLASH_SECTOR_BYTES * 2);
    }

    #[test]
    fn has_custom_firmware_detects_magic_tail_and_rejects_stock() {
        let mut custom_resp = vec![0u8; ATOMIC_TELEMETRY_LEN];
        custom_resp[5] = 0x8C; // bit15=1 硬件标志位 + 0x0CD7 (3287)
        custom_resp[6] = 0xD7;
        custom_resp[19] = CUSTOM_FW_MAGIC_TAIL;
        let custom_resp_ua_retry = custom_resp.clone();
        let bad_tail = vec![0u8; ATOMIC_TELEMETRY_LEN];

        let mock = MockScsiTransport::from_queue([
            Ok(custom_resp.clone()),
            // 托盘开合后首次收到 Unit Attention (06/28/00)，自动重试一次成功
            Err(TransportError::ScsiSense {
                status: 0x02,
                sk: 0x06,
                asc: 0x28,
                ascq: 0x00,
            }),
            Ok(custom_resp_ua_retry),
            // 原厂固件：05/20/00 直接判 false
            Err(TransportError::ScsiSense {
                status: 0x02,
                sk: 0x05,
                asc: 0x20,
                ascq: 0x00,
            }),
            // 非 0xA5 尾字节判 false
            Ok(bad_tail),
        ]);
        let mut proto = Mt1809Protocol::new(mock);

        assert!(proto.has_custom_firmware());
        assert!(proto.has_custom_firmware());
        assert!(!proto.has_custom_firmware());
        assert!(!proto.has_custom_firmware());

        // 同步验证 AtomicTelemetryPacket 与 DramWaveformSample 均对 fg_period 执行 15-bit 掩码 (& 0x7FFF)
        let pkt = AtomicTelemetryPacket::parse(&custom_resp).unwrap();
        assert_eq!(pkt.fg_period, 0x0CD7);
        let mut wf = [0u8; DRAM_WAVEFORM_RECORD_LEN];
        wf[3] = 0xC1;
        wf[4] = 0x23;
        wf[5] = 0x8C;
        wf[6] = 0xD7;
        let sample = DramWaveformSample::parse(&wf).unwrap();
        assert_eq!(sample.timer14, 0x0123);
        assert_eq!(sample.fg_period, 0x0CD7);

        let hist = proto.transport().history();
        assert_eq!(hist.len(), 5);
        assert_eq!(hist[0].cdb, vec![0xF1, 0xE0, 0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(hist[2].cdb, vec![0xF1, 0xE0, 0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
    }
}
