//! 标准 SCSI MMC（Multi-Media Commands）控制与介质信息读取（芯片无关）。

use litho_transport::ScsiTransport;
use serde::{Deserialize, Serialize};

use crate::{HalError, Result};

/// 默认标准 MMC 命令超时时间（秒）。
pub const DEFAULT_MMC_TIMEOUT_S: u32 = 15;

/// 标准 `INQUIRY (0x12)` 返回的驱动器识别信息。
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct InquiryInfo {
    pub vendor: String,
    pub product: String,
    pub revision: String,
}

/// 聚合的驱动器与当前介质信息。
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DriveInfo {
    pub vendor: String,
    pub product: String,
    pub revision: String,
    pub profile_id: u16,
    pub profile_name: String,
    pub disc_status: u8,
    pub media_id: String,
}

impl DriveInfo {
    /// `disc_status & 0x03 == 0` 表示空白盘。
    pub fn is_blank(&self) -> bool {
        (self.disc_status & 0x03) == 0
    }
}

/// 将 MMC Profile ID 映射为可读介质名称。
pub fn profile_name(profile_id: u16) -> String {
    match profile_id {
        0x0008 => "CD-ROM".to_string(),
        0x0009 => "CD-R".to_string(),
        0x000A => "CD-RW".to_string(),
        0x0010 => "DVD-ROM".to_string(),
        0x0011 => "DVD-R Sequential".to_string(),
        0x0014 => "DVD-RW Sequential".to_string(),
        0x0015 => "DVD-R Dual Layer".to_string(),
        0x001A => "DVD+RW".to_string(),
        0x001B => "DVD+R".to_string(),
        0x002B => "DVD+R Dual Layer".to_string(),
        other => format!("0x{other:04X}"),
    }
}

/// `TEST UNIT READY (0x00)`：返回驱动器是否就绪（不把 NOT READY 当成致命错误）。
pub fn test_unit_ready<T: ScsiTransport + ?Sized>(transport: &mut T) -> bool {
    let cdb = [0x00, 0, 0, 0, 0, 0];
    transport.no_data(&cdb, DEFAULT_MMC_TIMEOUT_S).is_ok()
}

/// `INQUIRY (0x12)`：读取 36 字节标准识别信息。
pub fn inquiry<T: ScsiTransport + ?Sized>(transport: &mut T) -> Result<InquiryInfo> {
    let cdb = [0x12, 0, 0, 0, 36, 0];
    let data = transport.data_in(&cdb, 36, DEFAULT_MMC_TIMEOUT_S)?;
    if data.len() < 36 {
        return Err(HalError::Drive(format!(
            "short INQUIRY response: {} bytes",
            data.len()
        )));
    }
    let vendor = String::from_utf8_lossy(&data[8..16]).trim().to_string();
    let product = String::from_utf8_lossy(&data[16..32]).trim().to_string();
    let revision = String::from_utf8_lossy(&data[32..36]).trim().to_string();
    Ok(InquiryInfo {
        vendor,
        product,
        revision,
    })
}

/// `GET CONFIGURATION (0x46)`：读取当前介质 Profile ID（失败或无盘时返回 `0x0000`）。
pub fn get_current_profile<T: ScsiTransport + ?Sized>(transport: &mut T) -> Result<u16> {
    let cdb = [0x46, 0, 0, 0, 0, 0, 0, 0, 8, 0];
    let data = transport.data_in(&cdb, 8, DEFAULT_MMC_TIMEOUT_S)?;
    if data.len() < 8 {
        return Err(HalError::Drive(format!(
            "short GET CONFIGURATION response: {} bytes",
            data.len()
        )));
    }
    Ok(u16::from_be_bytes([data[6], data[7]]))
}

fn read_disc_information<T: ScsiTransport + ?Sized>(transport: &mut T) -> Result<Vec<u8>> {
    let cdb = [0x51, 0, 0, 0, 0, 0, 0, 0, 32, 0];
    Ok(transport.data_in(&cdb, 32, DEFAULT_MMC_TIMEOUT_S)?)
}

/// `READ DISC INFORMATION (0x51)`：读取 `disc_status` 字节（`data[2]`）。
pub fn read_disc_status<T: ScsiTransport + ?Sized>(transport: &mut T) -> Result<u8> {
    let data = read_disc_information(transport)?;
    if data.len() < 3 {
        return Err(HalError::Drive(format!(
            "short READ DISC INFORMATION response: {} bytes",
            data.len()
        )));
    }
    Ok(data[2])
}

/// Read the open track's free blocks on a blank sequential disc.
pub fn read_blank_capacity<T: ScsiTransport + ?Sized>(transport: &mut T) -> Result<u32> {
    let info = read_disc_information(transport)?;
    if info.len() < 12 || info[2] & 3 != 0 {
        return Err(HalError::Drive("expected blank disc information".into()));
    }
    let track = u16::from_be_bytes([info[11], info[6]]);
    if track == 0 {
        return Err(HalError::Drive("blank disc has no open track".into()));
    }
    let [hi, lo] = track.to_be_bytes();
    let cdb = [0x52, 1, 0, 0, hi, lo, 0, 0, 40, 0];
    let reply = transport.data_in(&cdb, 40, DEFAULT_MMC_TIMEOUT_S)?;
    let free_blocks = reply
        .get(16..20)
        .and_then(|bytes| <[u8; 4]>::try_from(bytes).ok())
        .map(u32::from_be_bytes)
        .filter(|&blocks| blocks > 0);
    free_blocks.ok_or_else(|| HalError::Drive("blank track capacity unavailable".into()))
}

/// `READ DISC STRUCTURE (0xAD, Format 0x0E)`：提取 DVD-R/-RW 12 字节 Manufacturer ID（MID）。
pub fn read_dvdr_mid<T: ScsiTransport + ?Sized>(transport: &mut T) -> Result<String> {
    let cdb = [0xAD, 0, 0, 0, 0, 0, 0, 0x0E, 0, 0x44, 0, 0];
    let data = transport.data_in(&cdb, 0x44, DEFAULT_MMC_TIMEOUT_S)?;
    if data.len() < 35 {
        return Err(HalError::Drive(format!(
            "short READ DISC STRUCTURE(0x0E) response: {} bytes",
            data.len()
        )));
    }
    // Field 3 (bytes 21..27) + Field 4 (bytes 29..35)
    let mut raw = Vec::with_capacity(12);
    raw.extend_from_slice(&data[21..27]);
    raw.extend_from_slice(&data[29..35]);
    while raw.last() == Some(&0) {
        raw.pop();
    }
    Ok(String::from_utf8_lossy(&raw).trim().to_string())
}

/// 标准 MMC-4 `SET STREAMING (0xB6)` Performance Descriptor 默认结束 LBA（覆盖 4.7 GB 单层 DVD）。
pub const SET_STREAMING_DEFAULT_END_LBA: u32 = 0x0024_0000;

/// 标准 MMC-4 `SET STREAMING (0xB6)`：发送 28 字节 Performance Descriptor 约束主轴读/写速率。
///
/// - `RDD = 0`（应用目标速率而非恢复默认）
/// - `Start LBA = 0x0000_0000`，`End LBA = 0x0024_0000`
/// - `Read Size = read_kbps`，`Read Time = 1000 ms`
/// - `Write Size = write_kbps`，`Write Time = 1000 ms`
pub fn set_streaming_kbps<T: ScsiTransport + ?Sized>(
    transport: &mut T,
    read_kbps: u16,
    write_kbps: u16,
) -> Result<()> {
    let cdb = [0xB6, 0, 0, 0, 0, 0, 0, 0, 0x00, 0x00, 0x1C, 0];
    let mut desc = [0u8; 28];
    // Byte 0: Flags (RDD = 0)
    // Bytes 4..8: Start LBA = 0
    // Bytes 8..12: End LBA = 0x0024_0000
    desc[8..12].copy_from_slice(&SET_STREAMING_DEFAULT_END_LBA.to_be_bytes());
    // Bytes 12..16: Read Size (KB)
    desc[12..16].copy_from_slice(&(read_kbps as u32).to_be_bytes());
    // Bytes 16..20: Read Time (ms) = 1000
    desc[16..20].copy_from_slice(&1000u32.to_be_bytes());
    // Bytes 20..24: Write Size (KB)
    desc[20..24].copy_from_slice(&(write_kbps as u32).to_be_bytes());
    // Bytes 24..28: Write Time (ms) = 1000
    desc[24..28].copy_from_slice(&1000u32.to_be_bytes());

    transport.data_out(&cdb, &desc, DEFAULT_MMC_TIMEOUT_S)?;
    Ok(())
}

/// `SET CD SPEED (0xBB)` + 补发 `SET STREAMING (0xB6)`：设置读/写倍速（KB/s；DVD 1x = 1385, 2x = 2770, 4x = 5540）。
///
/// 部分光驱在读取已封盘 DVD-R（`Profile = 0x0010 DVD-ROM`）时会忽略较老的 `0xBB` 而拉升至高速 CAV；
/// 补发标准 MMC-4 `SET STREAMING (0xB6)` 可有效锁住目标转速。若设备不支持 `0xB6` 则静默忽略。
pub fn set_speed_kbps<T: ScsiTransport + ?Sized>(
    transport: &mut T,
    read_kbps: u16,
    write_kbps: u16,
) -> Result<()> {
    let [r_hi, r_lo] = read_kbps.to_be_bytes();
    let [w_hi, w_lo] = write_kbps.to_be_bytes();
    let cdb = [0xBB, 0, r_hi, r_lo, w_hi, w_lo, 0, 0, 0, 0, 0, 0];
    transport.no_data(&cdb, DEFAULT_MMC_TIMEOUT_S)?;
    let _ = set_streaming_kbps(transport, read_kbps, write_kbps);
    Ok(())
}

/// `SEEK(10) (0x2B)`：寻道至逻辑扇区 `lba`（DVD 上 `PSN = LBA + 0x030000`）。
pub fn seek_lba<T: ScsiTransport + ?Sized>(transport: &mut T, lba: u32) -> Result<()> {
    let [b0, b1, b2, b3] = lba.to_be_bytes();
    let cdb = [0x2B, 0, b0, b1, b2, b3, 0, 0, 0, 0];
    transport.no_data(&cdb, DEFAULT_MMC_TIMEOUT_S)?;
    Ok(())
}

/// `SYNCHRONIZE CACHE (0x35)`：将光驱写缓冲落盘并停止当前写入流（分段写入 / Raw PSN 跳写前必须调用）。
pub fn synchronize_cache<T: ScsiTransport + ?Sized>(
    transport: &mut T,
    immed: bool,
) -> Result<()> {
    let flags = if immed { 0x02 } else { 0x00 };
    let cdb = [0x35, flags, 0, 0, 0, 0, 0, 0, 0, 0];
    transport.no_data(&cdb, DEFAULT_MMC_TIMEOUT_S)?;
    Ok(())
}

/// `START STOP UNIT (0x1B)`：控制主轴启停与托盘进出。
///
/// - `start = true, load_eject = false` (`flags = 0x01`)：唤醒并旋转主轴电机
/// - `start = false, load_eject = false` (`flags = 0x00`)：停止主轴电机
/// - `start = false, load_eject = true` (`flags = 0x02`)：弹出托盘
/// - `start = true, load_eject = true` (`flags = 0x03`)：收回托盘并启转
pub fn start_stop_unit<T: ScsiTransport + ?Sized>(
    transport: &mut T,
    start: bool,
    load_eject: bool,
) -> Result<()> {
    let flags = u8::from(start) | (u8::from(load_eject) << 1);
    let cdb = [0x1B, 0, 0, 0, flags, 0];
    transport.no_data(&cdb, DEFAULT_MMC_TIMEOUT_S)?;
    Ok(())
}

/// 聚合查询驱动器与当前光盘基础信息。
pub fn get_drive_info<T: ScsiTransport + ?Sized>(transport: &mut T) -> Result<DriveInfo> {
    let inq = inquiry(transport)?;
    let profile_id = get_current_profile(transport).unwrap_or(0);
    let disc_status = read_disc_status(transport).unwrap_or(0xFF);
    let media_id = if matches!(profile_id, 0x0011 | 0x0014 | 0x0015) {
        read_dvdr_mid(transport).unwrap_or_default()
    } else {
        String::new()
    };
    Ok(DriveInfo {
        vendor: inq.vendor,
        product: inq.product,
        revision: inq.revision,
        profile_id,
        profile_name: profile_name(profile_id),
        disc_status,
        media_id,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use litho_transport::mock::MockScsiTransport;

    #[test]
    fn blank_capacity_uses_reported_track_and_free_blocks() {
        let mut disc = vec![0; 32];
        disc[6] = 2;
        disc[11] = 1;
        let mut track = vec![0; 40];
        track[16..20].copy_from_slice(&2_297_888u32.to_be_bytes());
        let mut transport = MockScsiTransport::from_queue([Ok(disc), Ok(track)]);

        assert_eq!(read_blank_capacity(&mut transport).unwrap(), 2_297_888);
        assert_eq!(transport.history()[1].cdb, [0x52, 1, 0, 0, 1, 2, 0, 0, 40, 0]);
    }
}
