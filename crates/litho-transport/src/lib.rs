//! [1. 接口区] 光驱底层传输与调试接口抽象。
//!
//! 职责：
//! - 屏蔽 OS 差异（Windows SPTI / Linux SG_IO）
//! - 抽象不同芯片/固件版本的 Vendor CDB 指令差异（如 MT1809 `0xF1`/`0xF3` 家族）
//! - 不包含具体业务算法或高级伺服状态机

pub mod mock;
pub mod mt1809;
#[cfg(windows)]
pub mod spti;

use thiserror::Error;

pub use mt1809::{
    DebugCdbProfile, MMIO_4000_DUMP_LEN, Mt1809Protocol, OPTICAL_SCAN_FRAME_LEN, OpticalFeedback,
    OpticalScanSample, SERVO_DSP_PAGE_DUMP_LEN,
};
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
}
