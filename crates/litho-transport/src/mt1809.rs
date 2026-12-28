//! MediaTek MT1809 / QSI DDW-243S 芯片调试协议族实现。
//!
//! 覆盖：
//! - `Vendor 0xF1 0x02` / `0xF1 0x01`（抽象为可替换的 [`DebugCdbProfile`]，支持同系不同指令映射）
//! - `Vendor 0xF3 0x0C`（`0x00` / `0x01` / `0x07` / `0x2A` 扫描与光学反馈控制）
//! - `Vendor 0xF3 0x0E`（`0x00` / `0x80` 16 B 光学质量扫描、`0x04` / `0x05` 批量 MMIO Dump）
//!
//! # 安全红线
//! 本模块 **严禁** 暴露或实现任何 `Vendor 0xF3 0x0F`（QSI Flash / EEPROM / 序列号烧录）命令。

use crate::{DebugMemoryBus, Result, ScsiTransport, TransportError};

/// 默认 SCSI 命令超时时间（秒）。
pub const DEFAULT_VENDOR_TIMEOUT_S: u32 = 15;

/// `Vendor 0xF3 0x0E 0x04` 批量导出的 `MMIO[0x4000..0x42FF]` 长度（768 字节）。
pub const MMIO_4000_DUMP_LEN: usize = 768;

/// `Vendor 0xF3 0x0E 0x05` 批量导出的 `MMIO[0x5500..0x55FF]` 长度（256 字节）。
pub const SERVO_DSP_PAGE_DUMP_LEN: usize = 256;

/// `Vendor 0xF3 0x0E 0x00/0x80` 光学质量扫描返回的单帧长度（16 字节）。
pub const OPTICAL_SCAN_FRAME_LEN: usize = 16;

/// DVD 单扇区用户数据字节数。
pub const DVD_SECTOR_BYTES: usize = 2048;

/// DVD 单个 ECC Block 扇区数（Raw PSN `WRITE(12) + "tG"` 强制 16-扇区对齐）。
pub const DVD_ECC_BLOCK_SECTORS: u32 = 16;

/// `WRITE(12) (0xAA)` / `READ(12) (0xA8)` 隐藏工厂原始物理扇区（Raw PSN）口令 `CDB[10..11] = "tG"`。
pub const MT1809_RAW_PSN_MAGIC: [u8; 2] = [0x74, 0x47];

/// `MODE SELECT(10)` LabelFlash / DiscT@2 参数页代码（`B00:0x65C4`）。
pub const LABELFLASH_MODE_PAGE_CODE: u8 = 0x2D;

/// `MODE SELECT(10)` Page `0x2D` 参数表总长度（8 B Header + 192 B Page = `0xC8 = 200` B）。
pub const LABELFLASH_MODE_PARAM_LEN: usize = 0xC8;

/// LabelFlash / DiscT@2 单扇区字节数（`2352 B` 主通道 + `96 B` 子通道 = `2448 B`，对应 `MMIO[0x4616] = 0x0E`）。
pub const LABELFLASH_SECTOR_BYTES: usize = 2448;

/// LabelFlash 单扇区主通道有效字节数（98 帧 × 24 B）。
pub const LABELFLASH_MAIN_CHANNEL_BYTES: usize = 2352;

/// LabelFlash 单扇区子通道字节数。
pub const LABELFLASH_SUBCHANNEL_BYTES: usize = 96;

/// LabelFlash 单次 `WRITE(12)` 最大扇区数（`0x1A = 26` 扇区 = `63,648 B`，对齐 `lls.dll` / `labelflash-rs`）。
pub const LABELFLASH_MAX_WRITE_SECTORS: usize = 26;

/// 硬件实证：`B12:0xD8DA` 将 `MMIO[0x4500]` 设为 `0x4C`（CD-R RAW-96 + CIRC + EFM 硬件通道），
/// 因此 Phase B Raw Bitstream 路径必须经宿主侧 `CircDeinterleaver` 预解交织才能抵消硬件 CIRC 交织器。
pub const LABELFLASH_REQUIRES_CIRC: bool = true;

/// `MODE SENSE(10)` Page `0x2D` 内嵌的单个绘制速度/道距档位描述项（12 B）。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LabelFlashDrawMode {
    pub index: usize,
    pub rpm_num: u16,
    pub rpm_den: u16,
    pub pitch_num: u16,
    pub pitch_den: u16,
    pub raw: [u8; 12],
}

impl LabelFlashDrawMode {
    pub fn rpm(&self) -> f64 {
        if self.rpm_den == 0 {
            0.0
        } else {
            f64::from(self.rpm_num) / f64::from(self.rpm_den)
        }
    }

    pub fn track_pitch_um(&self) -> f64 {
        if self.pitch_den == 0 {
            0.0
        } else {
            f64::from(self.pitch_num) / f64::from(self.pitch_den)
        }
    }
}

/// `MODE SENSE(10) Page 0x2D` 解析结果（保留原厂 192 B 参数表以便精确突变回写 `MODE SELECT(10)`）。
#[derive(Debug, Clone)]
pub struct LabelFlashModePage2D {
    pub raw_page: Vec<u8>,
    pub page_code: u8,
    pub page_length: u8,
    pub mode_active: bool,
    pub capability_mask: u8,
    pub num_draw_modes: u8,
    pub rpm: f64,
    pub track_pitch_um: f64,
    pub ring_step_div: u16,
    pub dpi_or_res: f64,
    pub disc_diameter_mm: f64,
    pub contrast: u16,
    pub draw_modes: Vec<LabelFlashDrawMode>,
}

fn lf_read_u16_be(buf: &[u8], off: usize) -> u16 {
    if off + 2 > buf.len() {
        return 0;
    }
    u16::from_be_bytes([buf[off], buf[off + 1]])
}

fn lf_read_rational(buf: &[u8], off: usize) -> f64 {
    let num = lf_read_u16_be(buf, off);
    let den = lf_read_u16_be(buf, off + 2);
    if den == 0 {
        0.0
    } else {
        f64::from(num) / f64::from(den)
    }
}

impl LabelFlashModePage2D {
    pub fn supports_cd_disctattoo(&self) -> bool {
        (self.capability_mask & 0x01) != 0
    }

    pub fn supports_dvd_disctattoo(&self) -> bool {
        (self.capability_mask & 0x02) != 0
    }

    pub fn supports_labelflash(&self) -> bool {
        (self.capability_mask & 0x04) != 0
    }

    /// 解析 `MODE SENSE(10)` 返回的完整响应帧（8 B Header + Block Descriptor + Page `0x2D`）。
    pub fn parse(mode_sense_10_data: &[u8]) -> Result<Self> {
        if mode_sense_10_data.len() < 10 {
            return Err(TransportError::Io(
                "MODE SENSE(10) Page 0x2D response too short".into(),
            ));
        }
        let bd_len = lf_read_u16_be(mode_sense_10_data, 6) as usize;
        let page_off = 8 + bd_len;
        if page_off + 2 > mode_sense_10_data.len() {
            return Err(TransportError::Io(
                "Mode Page 0x2D offset out of range".into(),
            ));
        }
        let page_code = mode_sense_10_data[page_off] & 0x3F;
        if page_code != LABELFLASH_MODE_PAGE_CODE {
            return Err(TransportError::Io(format!(
                "expected Mode Page 0x2D, got 0x{page_code:02X}"
            )));
        }
        let page_length = mode_sense_10_data[page_off + 1];
        let end = (page_off + 2 + page_length as usize).min(mode_sense_10_data.len());
        let raw_page = mode_sense_10_data[page_off..end].to_vec();

        let mode_active = raw_page.get(0x08).copied().unwrap_or(0) != 0;
        let capability_mask = raw_page.get(0x09).copied().unwrap_or(0);
        let num_draw_modes = raw_page.get(0x0A).copied().unwrap_or(0) & 0x07;

        let rpm = lf_read_rational(&raw_page, 0x24);
        let track_pitch_um = lf_read_rational(&raw_page, 0x2A);
        let ring_step_div = lf_read_u16_be(&raw_page, 0x34).max(1);
        let dpi_or_res = lf_read_rational(&raw_page, 0x36);
        let disc_diameter_mm = lf_read_rational(&raw_page, 0x40);
        let contrast = lf_read_u16_be(&raw_page, 0x4C);

        let mut draw_modes = Vec::new();
        for idx in 0..(num_draw_modes as usize) {
            let off = 0x54 + idx * 12;
            if off + 12 <= raw_page.len() {
                let mut raw = [0u8; 12];
                raw.copy_from_slice(&raw_page[off..off + 12]);
                draw_modes.push(LabelFlashDrawMode {
                    index: idx,
                    rpm_num: lf_read_u16_be(&raw, 0),
                    rpm_den: lf_read_u16_be(&raw, 2),
                    pitch_num: lf_read_u16_be(&raw, 4),
                    pitch_den: lf_read_u16_be(&raw, 6),
                    raw,
                });
            }
        }

        Ok(Self {
            raw_page,
            page_code,
            page_length,
            mode_active,
            capability_mask,
            num_draw_modes,
            rpm,
            track_pitch_um,
            ring_step_div,
            dpi_or_res,
            disc_diameter_mm,
            contrast,
            draw_modes,
        })
    }

    /// 构造精确对齐 `lls.dll` / `labelflash-rs` 的 `MODE SELECT(10)` 参数列表（8 B 全零头 + 突变后的 Page `0x2D`）。
    ///
    /// 保留原厂读出的 `RPM / track_pitch / ring_step_div / dpi / draw_modes`，仅突变：
    /// - `page[0x00] = 0x2D`
    /// - `page[0x02..0x06] = [0x43, 0x01, 0x40, 0x7F]`
    /// - `page[0x06] = (orig & 0x0F) | 0x0F`
    /// - `page[0x07] = (orig & 0x0F) | 0xC0`
    /// - `page[0x08] = 0x01 / 0x00`
    /// - `page[0x24..0x28]` & `page[0x2A..0x2E]`（当 `draw_mode_index` 指定时从表项拷贝）
    /// - `page[0x4C..0x4E] = contrast.to_be_bytes()`
    pub fn build_mode_select_payload(
        &self,
        enable_drawing: bool,
        contrast: u16,
        draw_mode_index: Option<usize>,
        allow_overdrive: bool,
    ) -> Result<Vec<u8>> {
        if self.raw_page.len() < 0x60 {
            return Err(TransportError::Io(format!(
                "Mode Page 0x2D too short ({} bytes)",
                self.raw_page.len()
            )));
        }
        let clamped_contrast = if allow_overdrive {
            contrast.max(1)
        } else {
            contrast.clamp(1, 100)
        };
        let mut page = self.raw_page.clone();
        page[0x00] = LABELFLASH_MODE_PAGE_CODE;
        page[0x02] = 0x43;
        page[0x03] = 0x01;
        page[0x04] = 0x40;
        page[0x05] = 0x7F;
        page[0x06] = (page[0x06] & 0x0F) | 0x0F;
        page[0x07] = (page[0x07] & 0x0F) | 0xC0;
        page[0x08] = u8::from(enable_drawing);

        if let Some(req_idx) = draw_mode_index
            && !self.draw_modes.is_empty()
        {
            let idx = req_idx.min(self.draw_modes.len() - 1);
            let off = 0x54 + idx * 12;
            if off + 8 <= page.len() {
                let a = [page[off], page[off + 1], page[off + 2], page[off + 3]];
                let b = [page[off + 4], page[off + 5], page[off + 6], page[off + 7]];
                page[0x24..0x28].copy_from_slice(&a);
                page[0x2A..0x2E].copy_from_slice(&b);
            }
        }

        let [c_hi, c_lo] = clamped_contrast.to_be_bytes();
        page[0x4C] = c_hi;
        page[0x4D] = c_lo;

        let mut payload = Vec::with_capacity(8 + page.len());
        payload.extend_from_slice(&[0u8; 8]);
        payload.extend_from_slice(&page);
        Ok(payload)
    }
}

/// Milestone 1/2 定制固件 `0xF1 0xE0` 原子遥测包长度（20 字节，尾字节 `0xA5`）。
pub const ATOMIC_TELEMETRY_LEN: usize = 20;

/// Milestone 2 定制固件 `0xF1 0xE1` DRAM 高速录波每条记录长度（16 字节）。
pub const DRAM_WAVEFORM_RECORD_LEN: usize = 16;

/// Milestone 1/2 定制固件 PIO 响应尾字节校验魔数。
pub const CUSTOM_FW_MAGIC_TAIL: u8 = 0xA5;

/// Milestone 1/2 `0xF1 0xE0` 原子遥测数据包（20 字节大端帧）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AtomicTelemetryPacket {
    pub lpp_psn: u32,
    pub timer14: u16,
    pub fg_period: u16,
    pub mmio_5503: u8,
    pub wd_flags: u8,
    pub wd_reason: u8,
    pub sbad_dc: u16,
    pub rf_top: i16,
    pub rf_center: i16,
    pub rf_bottom: i16,
    pub rf_status: u8,
    pub raw: [u8; ATOMIC_TELEMETRY_LEN],
}

impl AtomicTelemetryPacket {
    pub fn parse(data: &[u8]) -> Result<Self> {
        if data.len() < ATOMIC_TELEMETRY_LEN {
            return Err(TransportError::Io(format!(
                "short 0xF1 0xE0 telemetry packet: got {} bytes, expected {ATOMIC_TELEMETRY_LEN}",
                data.len()
            )));
        }
        if data[19] != CUSTOM_FW_MAGIC_TAIL {
            return Err(TransportError::Io(format!(
                "invalid 0xF1 0xE0 magic tail: 0x{:02X} (expected 0x{CUSTOM_FW_MAGIC_TAIL:02X})",
                data[19]
            )));
        }
        let mut raw = [0u8; ATOMIC_TELEMETRY_LEN];
        raw.copy_from_slice(&data[..ATOMIC_TELEMETRY_LEN]);
        Ok(Self {
            lpp_psn: ((raw[0] as u32) << 16) | ((raw[1] as u32) << 8) | (raw[2] as u32),
            timer14: u16::from_be_bytes([raw[3], raw[4]]) & 0x3FFF,
            fg_period: u16::from_be_bytes([raw[5], raw[6]]) & 0x7FFF,
            mmio_5503: raw[7],
            wd_flags: raw[8],
            wd_reason: raw[9],
            sbad_dc: u16::from_be_bytes([raw[10], raw[11]]),
            rf_top: i16::from_be_bytes([raw[12], raw[13]]),
            rf_center: i16::from_be_bytes([raw[14], raw[15]]),
            rf_bottom: i16::from_be_bytes([raw[16], raw[17]]),
            rf_status: raw[18],
            raw,
        })
    }
}

/// Milestone 2 `0xF1 0xE1` DRAM 高速录波完成摘要（8 字节）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DramRecordSummary {
    pub flags: u8,
    pub sample_count: u16,
    pub last_psn_mid: u8,
    pub last_psn_lo: u8,
}

impl DramRecordSummary {
    pub fn parse(data: &[u8]) -> Result<Self> {
        if data.len() < 8 || data[0] != 0xE1 || data[7] != CUSTOM_FW_MAGIC_TAIL {
            return Err(TransportError::Io(format!(
                "invalid 0xF1 0xE1 summary packet: {data:02X?}"
            )));
        }
        Ok(Self {
            flags: data[1],
            sample_count: u16::from_be_bytes([data[2], data[3]]),
            last_psn_mid: data[4],
            last_psn_lo: data[5],
        })
    }
}

/// Milestone 2 `0xF1 0xE1` 写入外部 DRAM 的单条 16 字节波形记录。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DramWaveformSample {
    pub lpp_psn: u32,
    pub timer14: u16,
    pub fg_period: u16,
    pub angle64_raw: u8,
    pub mmio_5503: u8,
    pub mmio_565a: u8,
    pub sbad_dc: u16,
    pub rf_top: i16,
    pub rf_bottom: i16,
}

impl DramWaveformSample {
    pub fn parse(chunk: &[u8]) -> Result<Self> {
        if chunk.len() < DRAM_WAVEFORM_RECORD_LEN {
            return Err(TransportError::Io(format!(
                "short DRAM waveform record: got {} bytes, expected {DRAM_WAVEFORM_RECORD_LEN}",
                chunk.len()
            )));
        }
        Ok(Self {
            lpp_psn: ((chunk[0] as u32) << 16) | ((chunk[1] as u32) << 8) | (chunk[2] as u32),
            timer14: u16::from_be_bytes([chunk[3], chunk[4]]) & 0x3FFF,
            fg_period: u16::from_be_bytes([chunk[5], chunk[6]]) & 0x7FFF,
            angle64_raw: chunk[7],
            mmio_5503: chunk[8],
            mmio_565a: chunk[9],
            sbad_dc: u16::from_be_bytes([chunk[10], chunk[11]]),
            rf_top: i16::from_be_bytes([chunk[12], chunk[13]]),
            rf_bottom: i16::from_be_bytes([chunk[14], chunk[15]]),
        })
    }
}

/// Milestone 2 `0xF1 0xE4` 2D 动态功率查表配置确认包（4 字节）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LutConfigAck {
    pub m2_flags: u8,
    pub rows: u8,
}

impl LutConfigAck {
    pub fn parse(data: &[u8]) -> Result<Self> {
        if data.len() < 4 || data[0] != 0xE4 || data[3] != CUSTOM_FW_MAGIC_TAIL {
            return Err(TransportError::Io(format!(
                "invalid 0xF1 0xE4 ack packet: {data:02X?}"
            )));
        }
        Ok(Self {
            m2_flags: data[1],
            rows: data[2],
        })
    }
}

/// 可替换的芯片底层内存/MMIO 调试指令映射描述。
///
/// 通过替换该映射，可在不改动上层驱动的前提下快速兼容同系但 Opcode/CDB 布局略有不同的光驱固件。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DebugCdbProfile {
    /// Whether XDATA commands use a 10-byte rather than a 12-byte CDB.
    pub short_xdata_cdb: bool,
    /// 读内存主 Opcode（MT1809 为 `0xF1`）。
    pub read_opcode: u8,
    /// 读内存子命令（MT1809 为 `0x02`）。
    pub read_subcmd: u8,
    /// 读内存 Data-In 返回长度（MT1809 为 `4` 字节）。
    pub read_response_len: usize,
    /// 目标字节在返回缓冲中的下标（MT1809 为 `3`）。
    pub read_value_offset: usize,
    /// 写内存主 Opcode（MT1809 为 `0xF1`）。
    pub write_opcode: u8,
    /// 写内存子命令（MT1809 为 `0x01`）。
    pub write_subcmd: u8,
    /// 写内存目标字节在 CDB 中的下标（MT1809 为 `9`）。
    pub write_value_cdb_offset: usize,
    /// 读命令 SCSI 返回触发标志（MT1809 为 `CDB[6] = 0x01`）。
    pub read_scsi_return_flag: u8,
}

impl DebugCdbProfile {
    /// Pioneer DVR-220L / QSI DDW-243S (MT1809) 实机验证通过的标准 CDB 映射。
    pub const MT1809: Self = Self {
        short_xdata_cdb: false,
        read_opcode: 0xF1,
        read_subcmd: 0x02,
        read_response_len: 4,
        read_value_offset: 3,
        write_opcode: 0xF1,
        write_subcmd: 0x01,
        write_value_cdb_offset: 9,
        read_scsi_return_flag: 0x01,
    };

    /// ASUS SDRW-08D2S-U A814, verified with USB ID 0e8d:1887.
    pub const ASUS_A814: Self = Self {
        short_xdata_cdb: true,
        ..Self::MT1809
    };

    fn xdata_cdb_len(&self) -> usize {
        if self.short_xdata_cdb { 10 } else { 12 }
    }

    /// 构造 12 字节单字节内存读取 CDB。
    pub fn build_read_cdb(&self, addr: u16) -> [u8; 12] {
        [
            self.read_opcode,
            self.read_subcmd,
            0x00,
            0x00,
            (addr >> 8) as u8,
            (addr & 0xFF) as u8,
            self.read_scsi_return_flag,
            0x00,
            0x00,
            0x00,
            0x00,
            0x00,
        ]
    }

    /// 构造 12 字节单字节内存写入 CDB。
    pub fn build_write_cdb(&self, addr: u16, val: u8) -> [u8; 12] {
        let mut cdb = [
            self.write_opcode,
            self.write_subcmd,
            0x00,
            0x00,
            (addr >> 8) as u8,
            (addr & 0xFF) as u8,
            0x00,
            0x00,
            0x00,
            0x00,
            0x00,
            0x00,
        ];
        cdb[self.write_value_cdb_offset] = val;
        cdb
    }
}

/// `Vendor 0xF3 0x0E 0x00/0x80` 返回的 16 字节 DVD 光学质量扫描帧（`B14:0x4045`）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OpticalScanSample {
    /// 24-bit Big-Endian LBA（`frame[1..4]`）。
    pub lba: u32,
    /// Parity Inner Errors（`XDATA[0x8FB4:0x8FB5]`，`frame[4..6]`）。
    pub pie: u16,
    /// Parity Inner Failures（`XDATA[0x8F19:0x8F1A]`，`frame[6..8]`）。
    pub pif: u16,
    /// Parity Outer Errors（`XDATA[0x8FC0:0x8FC1]`，`frame[8..10]`）。
    pub poe: u16,
    /// 抖动/信号质量读数（`XDATA[0x8F24:0x8F25]`，`frame[10..12]`）。
    pub jitter: u16,
    /// 原始状态字节（`frame[0]`）。
    pub status_byte: u8,
}

impl OpticalScanSample {
    pub fn parse(frame: &[u8]) -> Result<Self> {
        if frame.len() < OPTICAL_SCAN_FRAME_LEN {
            return Err(TransportError::Io(format!(
                "short 0xF3 0x0E optical scan frame: got {} bytes, expected {}",
                frame.len(),
                OPTICAL_SCAN_FRAME_LEN
            )));
        }
        let lba = ((frame[1] as u32) << 16) | ((frame[2] as u32) << 8) | (frame[3] as u32);
        let pie = u16::from_be_bytes([frame[4], frame[5]]);
        let pif = u16::from_be_bytes([frame[6], frame[7]]);
        let poe = u16::from_be_bytes([frame[8], frame[9]]);
        let jitter = u16::from_be_bytes([frame[10], frame[11]]);
        Ok(Self {
            lba,
            pie,
            pif,
            poe,
            jitter,
            status_byte: frame[0],
        })
    }
}

/// `Vendor 0xF3 0x0C 0x2A` 返回的 4 字节光学反馈读数（`B05:0x5B2E → B04:0x9A44`）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OpticalFeedback {
    /// 原始 4 字节返回载荷（`[0x00, 0x00, hi, lo]`）。
    pub raw: [u8; 4],
    /// Servo DSP `0xC2` 相对基准差值（16-bit Big-Endian）。
    pub value: u16,
}

/// 运行期安全拦截：禁止任何途径发出 `Vendor 0xF3 0x0F`（Flash/EEPROM 烧录协议）。
#[inline]
fn ensure_safe_vendor_cdb(cdb: &[u8]) -> Result<()> {
    if cdb.len() >= 2 && cdb[0] == 0xF3 && cdb[1] == 0x0F {
        return Err(TransportError::Io(
            "SAFETY BLOCK: Vendor 0xF3 0x0F (Flash/EEPROM write protocol) is strictly forbidden"
                .to_string(),
        ));
    }
    Ok(())
}

/// MT1809 协议族封装：组合任意 [`ScsiTransport`] 与可替换的 [`DebugCdbProfile`]。
pub struct Mt1809Protocol<T: ScsiTransport> {
    transport: T,
    profile: DebugCdbProfile,
    timeout_s: u32,
}

impl<T: ScsiTransport> Mt1809Protocol<T> {
    /// 使用标准 MT1809 CDB 映射创建协议实例。
    pub fn new(transport: T) -> Self {
        Self {
            transport,
            profile: DebugCdbProfile::MT1809,
            timeout_s: DEFAULT_VENDOR_TIMEOUT_S,
        }
    }

    /// 使用自定义 [`DebugCdbProfile`] 创建协议实例（便于兼容同系不同固件指令差异）。
    pub fn with_profile(transport: T, profile: DebugCdbProfile) -> Self {
        Self {
            transport,
            profile,
            timeout_s: DEFAULT_VENDOR_TIMEOUT_S,
        }
    }

    pub fn set_timeout_s(&mut self, timeout_s: u32) {
        self.timeout_s = timeout_s.max(1);
    }

    pub fn profile(&self) -> DebugCdbProfile {
        self.profile
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }

    pub fn transport_mut(&mut self) -> &mut T {
        &mut self.transport
    }

    pub fn into_inner(self) -> T {
        self.transport
    }

    /// 便捷方法：连续读取 16-bit Big-Endian（高字节在 `addr`，低字节在 `addr + 1`）。
    pub fn read_mem16_be(&mut self, addr: u16) -> Result<u16> {
        let hi = self.read_mem8(addr)?;
        let lo = self.read_mem8(addr.wrapping_add(1))?;
        Ok(u16::from_be_bytes([hi, lo]))
    }

    /// 便捷方法：连续写入 16-bit Big-Endian（高字节在 `addr`，低字节在 `addr + 1`）。
    pub fn write_mem16_be(&mut self, addr: u16, val: u16) -> Result<()> {
        let [hi, lo] = val.to_be_bytes();
        self.write_mem8(addr, hi)?;
        self.write_mem8(addr.wrapping_add(1), lo)
    }

    /// 便捷方法：连续读取 24-bit Big-Endian（`addr`, `addr+1`, `addr+2`）。
    pub fn read_mem24_be(&mut self, addr: u16) -> Result<u32> {
        let b0 = self.read_mem8(addr)?;
        let b1 = self.read_mem8(addr.wrapping_add(1))?;
        let b2 = self.read_mem8(addr.wrapping_add(2))?;
        Ok(((b0 as u32) << 16) | ((b1 as u32) << 8) | (b2 as u32))
    }

    // --- Vendor 0xF3 0x0C：盘片扫描模式控制与光学反馈（B05:0x5A7B）---

    /// `Vendor 0xF3 0x0C 0x00`：开启质量扫描模式（置位 `XDATA[0x8F49].bit6`）。
    pub fn f3_0c_enable_scan(&mut self) -> Result<()> {
        let cdb = [0xF3, 0x0C, 0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        ensure_safe_vendor_cdb(&cdb)?;
        self.transport.no_data(&cdb, self.timeout_s)
    }

    /// `Vendor 0xF3 0x0C 0x01`：关闭质量扫描模式（清零 `XDATA[0x8F49].bit6`）。
    pub fn f3_0c_disable_scan(&mut self) -> Result<()> {
        let cdb = [0xF3, 0x0C, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        ensure_safe_vendor_cdb(&cdb)?;
        self.transport.no_data(&cdb, self.timeout_s)
    }

    /// `Vendor 0xF3 0x0C 0x07`：DVD 扫描寻道定位至 24-bit 物理扇区号 `psn`。
    ///
    /// `scan_mode = false` 为普通寻道，`scan_mode = true` 为扫描寻道（`CDB[6].bit0 = 1`）。
    pub fn f3_0c_seek_psn(&mut self, psn: u32, scan_mode: bool) -> Result<()> {
        let cdb = [
            0xF3,
            0x0C,
            0x07,
            ((psn >> 16) & 0xFF) as u8,
            ((psn >> 8) & 0xFF) as u8,
            (psn & 0xFF) as u8,
            u8::from(scan_mode),
            0,
            0,
            0,
            0,
            0,
        ];
        ensure_safe_vendor_cdb(&cdb)?;
        self.transport.no_data(&cdb, self.timeout_s)
    }

    /// `Vendor 0xF3 0x0C 0x2A`：读取 4 字节光学反馈读数（Servo DSP `0xC2` 相对基准差值）。
    pub fn f3_0c_read_optical_feedback(&mut self) -> Result<OpticalFeedback> {
        let cdb = [0xF3, 0x0C, 0x2A, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        ensure_safe_vendor_cdb(&cdb)?;
        let data = self.transport.data_in(&cdb, 4, self.timeout_s)?;
        if data.len() < 4 {
            return Err(TransportError::Io(format!(
                "short 0xF3 0x0C 0x2A response: got {} bytes, expected 4",
                data.len()
            )));
        }
        let raw = [data[0], data[1], data[2], data[3]];
        let value = u16::from_be_bytes([raw[2], raw[3]]);
        Ok(OpticalFeedback { raw, value })
    }

    // --- Vendor 0xF3 0x0E：光学质量扫描与批量 MMIO Dump（B05:0x5BF8）---

    /// `Vendor 0xF3 0x0E 0x00` / `0x80`：读取 16 字节 DVD 光学质量扫描帧（无 EEPROM 锁）。
    ///
    /// `use_subcmd_80 = false` 发送 `0x00`，`true` 发送 `0x80`。
    pub fn f3_0e_optical_scan(&mut self, use_subcmd_80: bool) -> Result<OpticalScanSample> {
        let sub = if use_subcmd_80 { 0x80 } else { 0x00 };
        let cdb = [0xF3, 0x0E, sub, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        ensure_safe_vendor_cdb(&cdb)?;
        let data = self
            .transport
            .data_in(&cdb, OPTICAL_SCAN_FRAME_LEN, self.timeout_s)?;
        OpticalScanSample::parse(&data)
    }

    /// `Vendor 0xF3 0x0E 0x04`：单条指令批量 Dump `MMIO[0x4000..0x42FF]`（768 字节）。
    pub fn f3_0e_dump_mmio_4000(&mut self) -> Result<Vec<u8>> {
        let cdb = [0xF3, 0x0E, 0x04, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        ensure_safe_vendor_cdb(&cdb)?;
        let data = self
            .transport
            .data_in(&cdb, MMIO_4000_DUMP_LEN, self.timeout_s)?;
        if data.len() < MMIO_4000_DUMP_LEN {
            return Err(TransportError::Io(format!(
                "short 0xF3 0x0E 0x04 dump: got {} bytes, expected {}",
                data.len(),
                MMIO_4000_DUMP_LEN
            )));
        }
        Ok(data)
    }

    /// `Vendor 0xF3 0x0E 0x05`：单条指令批量 Dump `MMIO[0x5500..0x55FF]`（256 字节 Servo DSP 页）。
    pub fn f3_0e_dump_servo_dsp_page(&mut self) -> Result<Vec<u8>> {
        let cdb = [0xF3, 0x0E, 0x05, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        ensure_safe_vendor_cdb(&cdb)?;
        let data = self
            .transport
            .data_in(&cdb, SERVO_DSP_PAGE_DUMP_LEN, self.timeout_s)?;
        if data.len() < SERVO_DSP_PAGE_DUMP_LEN {
            return Err(TransportError::Io(format!(
                "short 0xF3 0x0E 0x05 dump: got {} bytes, expected {}",
                data.len(),
                SERVO_DSP_PAGE_DUMP_LEN
            )));
        }
        Ok(data)
    }

    // --- Vendor 0xF1 0x05 / 0x06：外部 DRAM DMA 批量读写（B01:0x6C29 / 0x6C63）---

    /// `Vendor 0xF1 0x05`：通过 Host → DRAM DMA 批量写入外部 DRAM（24-bit 地址，长度 `1..=65535` 字节）。
    pub fn f1_05_write_dram(&mut self, dram_addr: u32, data: &[u8]) -> Result<()> {
        if dram_addr > 0x00FF_FFFF {
            return Err(TransportError::Io(format!(
                "0xF1 0x05 dram_addr out of 24-bit range: 0x{dram_addr:08X}"
            )));
        }
        if data.is_empty() || data.len() > u16::MAX as usize {
            return Err(TransportError::Io(format!(
                "0xF1 0x05 invalid length {} (expected 1..=65535)",
                data.len()
            )));
        }
        let [len_hi, len_lo] = (data.len() as u16).to_be_bytes();
        let cdb = [
            0xF1,
            0x05,
            0x00,
            ((dram_addr >> 16) & 0xFF) as u8,
            ((dram_addr >> 8) & 0xFF) as u8,
            (dram_addr & 0xFF) as u8,
            0x00,
            0x00,
            len_hi,
            len_lo,
            0x00,
            0x00,
        ];
        ensure_safe_vendor_cdb(&cdb)?;
        self.transport.data_out(&cdb, data, self.timeout_s)
    }

    /// `Vendor 0xF1 0x06`：通过 DRAM → Host DMA 批量读取外部 DRAM（24-bit 地址，长度 `1..=65535` 字节）。
    pub fn f1_06_read_dram(&mut self, dram_addr: u32, len: u16) -> Result<Vec<u8>> {
        if dram_addr > 0x00FF_FFFF {
            return Err(TransportError::Io(format!(
                "0xF1 0x06 dram_addr out of 24-bit range: 0x{dram_addr:08X}"
            )));
        }
        if len == 0 {
            return Err(TransportError::Io("0xF1 0x06 length must be > 0".into()));
        }
        let [len_hi, len_lo] = len.to_be_bytes();
        let cdb = [
            0xF1,
            0x06,
            0x00,
            ((dram_addr >> 16) & 0xFF) as u8,
            ((dram_addr >> 8) & 0xFF) as u8,
            (dram_addr & 0xFF) as u8,
            0x00,
            0x00,
            len_hi,
            len_lo,
            0x00,
            0x00,
        ];
        ensure_safe_vendor_cdb(&cdb)?;
        let data = self.transport.data_in(&cdb, len as usize, self.timeout_s)?;
        if data.len() < len as usize {
            return Err(TransportError::Io(format!(
                "short 0xF1 0x06 DRAM read: got {} bytes, expected {}",
                data.len(),
                len
            )));
        }
        Ok(data)
    }

    // --- 标准 READ(12) / WRITE(12) + "tG"（0x74 0x47）隐藏原始物理 PSN 读写 ---

    /// `READ(12) (0xA8)` + `"tG"`（`B04:0x8AFE`）：绕过 `+0x030000` 与逻辑边界，按 24-bit 物理 `psn` 读出 `sector_count` 个 2048 B 扇区。
    pub fn raw_psn_read12(&mut self, psn: u32, sector_count: u32) -> Result<Vec<u8>> {
        if psn > 0x00FF_FFFF {
            return Err(TransportError::Io(format!(
                "READ(12) tG psn out of 24-bit range: 0x{psn:08X}"
            )));
        }
        if sector_count == 0 || sector_count > 0x00FF_FFFF {
            return Err(TransportError::Io(format!(
                "READ(12) tG invalid sector_count: {sector_count}"
            )));
        }
        let expected_bytes = (sector_count as usize)
            .checked_mul(DVD_SECTOR_BYTES)
            .ok_or_else(|| TransportError::Io("READ(12) tG byte length overflow".into()))?;
        let cdb = [
            0xA8,
            0x00,
            0x00,
            ((psn >> 16) & 0xFF) as u8,
            ((psn >> 8) & 0xFF) as u8,
            (psn & 0xFF) as u8,
            0x00,
            ((sector_count >> 16) & 0xFF) as u8,
            ((sector_count >> 8) & 0xFF) as u8,
            (sector_count & 0xFF) as u8,
            MT1809_RAW_PSN_MAGIC[0],
            MT1809_RAW_PSN_MAGIC[1],
        ];
        ensure_safe_vendor_cdb(&cdb)?;
        let data = self.transport.data_in(&cdb, expected_bytes, self.timeout_s)?;
        if data.len() < expected_bytes {
            return Err(TransportError::Io(format!(
                "short READ(12) tG response: got {} bytes, expected {}",
                data.len(),
                expected_bytes
            )));
        }
        Ok(data)
    }

    /// `WRITE(12) (0xAA)` + `"tG"`（`B24:0x75B2` / `B25:0xA929`）：绕过 `+0x030000`、下界 `NWA (0x8819)` 与上界 `MaxPSN (0x8815)`，
    /// 向任意 16-扇区对齐物理 `psn` 写入主机自定义 2048 B 扇区数据（仍经硬件 ECC + EFMPlus）。
    ///
    /// 固件硬性约束：`psn <= 0x00FF_FFFF`、`psn & 0x0F == 0`、`data.len()` 为 `16 * 2048 = 32768` 字节的非零整数倍。
    pub fn raw_psn_write12(&mut self, psn: u32, data: &[u8]) -> Result<()> {
        if psn > 0x00FF_FFFF {
            return Err(TransportError::Io(format!(
                "WRITE(12) tG psn out of 24-bit range: 0x{psn:08X}"
            )));
        }
        if (psn & (DVD_ECC_BLOCK_SECTORS - 1)) != 0 {
            return Err(TransportError::Io(format!(
                "WRITE(12) tG psn 0x{psn:06X} is not 16-sector (ECC block) aligned"
            )));
        }
        let block_bytes = DVD_SECTOR_BYTES * DVD_ECC_BLOCK_SECTORS as usize;
        if data.is_empty() || !data.len().is_multiple_of(block_bytes) {
            return Err(TransportError::Io(format!(
                "WRITE(12) tG data length {} must be a non-zero multiple of {} bytes (16 sectors)",
                data.len(),
                block_bytes
            )));
        }
        let sector_count = (data.len() / DVD_SECTOR_BYTES) as u32;
        if sector_count > 0x00FF_FFFF {
            return Err(TransportError::Io(format!(
                "WRITE(12) tG sector_count out of 24-bit range: {sector_count}"
            )));
        }
        let cdb = [
            0xAA,
            0x00,
            0x00,
            ((psn >> 16) & 0xFF) as u8,
            ((psn >> 8) & 0xFF) as u8,
            (psn & 0xFF) as u8,
            0x00,
            ((sector_count >> 16) & 0xFF) as u8,
            ((sector_count >> 8) & 0xFF) as u8,
            (sector_count & 0xFF) as u8,
            MT1809_RAW_PSN_MAGIC[0],
            MT1809_RAW_PSN_MAGIC[1],
        ];
        ensure_safe_vendor_cdb(&cdb)?;
        self.transport.data_out(&cdb, data, self.timeout_s)
    }

    // --- LabelFlash / Phase B 预刻槽 Raw Bitstream 直通协议（B00:0x65C4 & B01:0x593B -> B12:0x58A2）---

    /// `MODE SENSE(10) (0x5A)` Page `0x2D`：读取光驱原厂完整 192 B LabelFlash 参数页
    /// （保留 `RPM / track_pitch / ring_step_div / dpi / draw_modes`）。
    pub fn mode_sense_labelflash(&mut self) -> Result<LabelFlashModePage2D> {
        let cdb = [
            0x5A,
            0x08,
            LABELFLASH_MODE_PAGE_CODE,
            0,
            0,
            0,
            0,
            0x01,
            0x00,
            0,
        ];
        ensure_safe_vendor_cdb(&cdb)?;
        let data = self.transport.data_in(&cdb, 256, self.timeout_s)?;
        LabelFlashModePage2D::parse(&data)
    }

    /// `MODE SELECT(10) (0x55)` 发送由 [`LabelFlashModePage2D::build_mode_select_payload`] 生成的完整参数列表。
    pub fn mode_select_labelflash_raw(&mut self, payload: &[u8]) -> Result<()> {
        if payload.len() > u16::MAX as usize || payload.len() < 10 {
            return Err(TransportError::Io(format!(
                "invalid MODE SELECT(10) Page 0x2D payload length: {}",
                payload.len()
            )));
        }
        let [len_hi, len_lo] = (payload.len() as u16).to_be_bytes();
        let cdb = [
            0x55, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, len_hi, len_lo, 0x00, 0x00, 0x00,
        ];
        ensure_safe_vendor_cdb(&cdb)?;
        self.transport.data_out(&cdb, payload, self.timeout_s)
    }

    /// `PREVENT ALLOW MEDIUM REMOVAL (0x1E)`：在 LabelFlash 流式刻录期间锁定/解锁仓门。
    pub fn prevent_medium_removal(&mut self, prevent: bool) -> Result<()> {
        let cdb = [0x1E, 0, 0, 0, u8::from(prevent), 0];
        ensure_safe_vendor_cdb(&cdb)?;
        self.transport.no_data(&cdb, self.timeout_s)
    }

    /// `MODE SELECT(10) (0x55)` Page `0x2D` 简版开关（仅用于快速探路或退回；正式流式写入请用
    /// [`Self::mode_sense_labelflash`] + [`Self::mode_select_labelflash_raw`] 保留原厂参数表）。
    pub fn mode_select_labelflash(&mut self, enable: bool) -> Result<()> {
        let [len_hi, len_lo] = (LABELFLASH_MODE_PARAM_LEN as u16).to_be_bytes();
        let cdb = [
            0x55, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, len_hi, len_lo, 0x00, 0x00, 0x00,
        ];
        ensure_safe_vendor_cdb(&cdb)?;
        let mut page = [0u8; LABELFLASH_MODE_PARAM_LEN];
        page[0x08] = LABELFLASH_MODE_PAGE_CODE;
        page[0x09] = (LABELFLASH_MODE_PARAM_LEN - 10) as u8; // 0xBE = 190 B
        page[0x10] = u8::from(enable);
        self.transport.data_out(&cdb, &page, self.timeout_s)
    }

    /// 原版 LabelFlash / Phase B `2448 B/扇区`（`2352 B` 主通道 + `96 B` 子通道）流式 `WRITE(12) (0xAA)`：
    /// 单包上限 `LABELFLASH_MAX_WRITE_SECTORS = 26` 扇区（`63,648 B`），对应硬件 `MMIO[0x4616] = 0x0E` 与 `MMIO[0x4500] = 0x4C`。
    pub fn labelflash_write12_raw2448(&mut self, lba: u32, data: &[u8]) -> Result<()> {
        if data.is_empty() || !data.len().is_multiple_of(LABELFLASH_SECTOR_BYTES) {
            return Err(TransportError::Io(format!(
                "LabelFlash raw2448 WRITE(12) data length {} must be a non-zero multiple of {} bytes",
                data.len(),
                LABELFLASH_SECTOR_BYTES
            )));
        }
        let sector_count = data.len() / LABELFLASH_SECTOR_BYTES;
        if sector_count > LABELFLASH_MAX_WRITE_SECTORS {
            return Err(TransportError::Io(format!(
                "LabelFlash raw2448 WRITE(12) sector_count {sector_count} exceeds max {LABELFLASH_MAX_WRITE_SECTORS}"
            )));
        }
        let [l0, l1, l2, l3] = lba.to_be_bytes();
        let [c0, c1, c2, c3] = (sector_count as u32).to_be_bytes();
        let cdb = [0xAA, 0x00, l0, l1, l2, l3, c0, c1, c2, c3, 0x00, 0x00];
        ensure_safe_vendor_cdb(&cdb)?;
        self.transport.data_out(&cdb, data, 30)
    }

    /// LabelFlash / Phase B 原始位流 `WRITE(12) (0xAA)`（2048 B 兼容简版；正式流式刻录请用 [`Self::labelflash_write12_raw2448`]）。
    pub fn labelflash_write12(&mut self, lba: u32, data: &[u8]) -> Result<()> {
        if data.is_empty() || !data.len().is_multiple_of(DVD_SECTOR_BYTES) {
            return Err(TransportError::Io(format!(
                "LabelFlash WRITE(12) data length {} must be a non-zero multiple of {} bytes",
                data.len(),
                DVD_SECTOR_BYTES
            )));
        }
        let sector_count = (data.len() / DVD_SECTOR_BYTES) as u32;
        let [l0, l1, l2, l3] = lba.to_be_bytes();
        let [c0, c1, c2, c3] = sector_count.to_be_bytes();
        let cdb = [0xAA, 0x00, l0, l1, l2, l3, c0, c1, c2, c3, 0x00, 0x00];
        ensure_safe_vendor_cdb(&cdb)?;
        self.transport.data_out(&cdb, data, self.timeout_s)
    }

    // --- Milestone 1 / 2 定制固件扩展指令（Vendor 0xF1 0xE0..0xE4）---

    /// 零副作用探测光驱是否已刷入本项目的魔改固件（Milestone 1 / 2 任意版本）。
    ///
    /// 发送只读 `0xF1 0xE0 flags=0x00`，仅当返回 `00/00/00`、20 字节完整帧且尾魔数等于
    /// `CUSTOM_FW_MAGIC_TAIL (0xA5)` 时返回 `true`；原厂固件（返回 `05/20/00` 或无效载荷）返回 `false`。
    /// 若首次调用收到 SCSI Unit Attention（`SK=0x06`，如托盘刚开合后的 `06/28/00`），自动重试一次再判定。
    pub fn has_custom_firmware(&mut self) -> bool {
        match self.f1_e0_atomic_telemetry(0x00) {
            Ok(_) => true,
            Err(TransportError::ScsiSense { sk: 0x06, .. }) => {
                self.f1_e0_atomic_telemetry(0x00).is_ok()
            }
            Err(_) => false,
        }
    }

    /// `0xF1 0xE0`：关中断原子遥测打包读（20 B 大端帧）。
    ///
    /// `flags`: `bit0` 采集 `SBAD_DC (DSP 0x5B)`，`bit1` 采集 `RF Envelope (0x5212..0x5216)`。
    pub fn f1_e0_atomic_telemetry(&mut self, flags: u8) -> Result<AtomicTelemetryPacket> {
        let cdb = [0xF1, 0xE0, flags, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        ensure_safe_vendor_cdb(&cdb)?;
        let data = self
            .transport
            .data_in(&cdb, ATOMIC_TELEMETRY_LEN, self.timeout_s)?;
        AtomicTelemetryPacket::parse(&data)
    }

    /// `0xF1 0xE1`：8051 高速 DRAM 录波器（连续采样 `count × 16 B` 写入外部 DRAM，返回 8 B 摘要）。
    ///
    /// `flags`: `bit0`=SBAD, `bit1`=RF_TOP/BOTTOM, `bit2`=等待主轴零点边沿 `0x4814.bit5`。
    pub fn f1_e1_dram_record(
        &mut self,
        flags: u8,
        dram_addr: u32,
        count: u16,
        delay_ticks: u8,
    ) -> Result<DramRecordSummary> {
        if dram_addr > 0x00FF_FFFF {
            return Err(TransportError::Io(format!(
                "0xF1 0xE1 dram_addr out of 24-bit range: 0x{dram_addr:08X}"
            )));
        }
        if count == 0 {
            return Err(TransportError::Io("0xF1 0xE1 count must be > 0".into()));
        }
        let [cnt_hi, cnt_lo] = count.to_be_bytes();
        let cdb = [
            0xF1,
            0xE1,
            flags,
            ((dram_addr >> 16) & 0xFF) as u8,
            ((dram_addr >> 8) & 0xFF) as u8,
            (dram_addr & 0xFF) as u8,
            cnt_hi,
            cnt_lo,
            delay_ticks,
            0,
            0,
            0,
        ];
        ensure_safe_vendor_cdb(&cdb)?;
        let data = self.transport.data_in(&cdb, 8, self.timeout_s)?;
        DramRecordSummary::parse(&data)
    }

    /// `0xF1 0xE2 mode=0x00`：单条指令批量读取 `2..=255` 字节连续 XDATA/MMIO。
    pub fn f1_e2_bulk_read_mem(&mut self, start_addr: u16, count: u8) -> Result<Vec<u8>> {
        if count < 2 {
            return Err(TransportError::Io(format!(
                "0xF1 0xE2 mem count {count} must be in 2..=255"
            )));
        }
        let [hi, lo] = start_addr.to_be_bytes();
        let cdb = [0xF1, 0xE2, 0x00, 0x00, hi, lo, count, 0, 0, 0, 0, 0];
        ensure_safe_vendor_cdb(&cdb)?;
        let data = self
            .transport
            .data_in(&cdb, count as usize, self.timeout_s)?;
        if data.len() < count as usize {
            return Err(TransportError::Io(format!(
                "short 0xF1 0xE2 mem read: got {} bytes, expected {count}",
                data.len()
            )));
        }
        Ok(data)
    }

    /// `0xF1 0xE2 mode=0x01`：单条指令批量读取 `1..=127` 个连续 16-bit Servo DSP 寄存器。
    pub fn f1_e2_bulk_read_dsp(&mut self, start_reg: u8, count: u8) -> Result<Vec<u16>> {
        if count == 0 || count > 127 {
            return Err(TransportError::Io(format!(
                "0xF1 0xE2 dsp count {count} must be in 1..=127"
            )));
        }
        let cdb = [0xF1, 0xE2, 0x01, 0x00, 0x00, start_reg, count, 0, 0, 0, 0, 0];
        ensure_safe_vendor_cdb(&cdb)?;
        let byte_len = (count as usize) * 2;
        let data = self.transport.data_in(&cdb, byte_len, self.timeout_s)?;
        if data.len() < byte_len {
            return Err(TransportError::Io(format!(
                "short 0xF1 0xE2 dsp read: got {} bytes, expected {byte_len}",
                data.len()
            )));
        }
        Ok(data
            .chunks_exact(2)
            .map(|c| u16::from_be_bytes([c[0], c[1]]))
            .collect())
    }

    /// `0xF1 0xE4`：原子配置 8051 内核 2D 动态功率查找表（`0x8FFA..0x8FFF` + `0x8FF4`）。
    ///
    /// `psn_start_hi16` 为起始物理 PSN 右移 8 位（`start_psn >> 8`），`rows` 为 ECC 块行数（`0` 表示 256 行）。
    pub fn f1_e4_configure_power_lut(
        &mut self,
        enable: bool,
        dram_addr: u32,
        psn_start_hi16: u16,
        rows: u8,
    ) -> Result<LutConfigAck> {
        if dram_addr > 0x00FF_FFFF {
            return Err(TransportError::Io(format!(
                "0xF1 0xE4 dram_addr out of 24-bit range: 0x{dram_addr:08X}"
            )));
        }
        let [psn_hi, psn_mid] = psn_start_hi16.to_be_bytes();
        let cdb = [
            0xF1,
            0xE4,
            u8::from(enable),
            ((dram_addr >> 16) & 0xFF) as u8,
            ((dram_addr >> 8) & 0xFF) as u8,
            (dram_addr & 0xFF) as u8,
            psn_hi,
            psn_mid,
            rows,
            0,
            0,
            0,
        ];
        ensure_safe_vendor_cdb(&cdb)?;
        let data = self.transport.data_in(&cdb, 4, self.timeout_s)?;
        LutConfigAck::parse(&data)
    }
}

impl<T: ScsiTransport> DebugMemoryBus for Mt1809Protocol<T> {
    fn read_mem8(&mut self, addr: u16) -> Result<u8> {
        let cdb = self.profile.build_read_cdb(addr);
        let cdb = &cdb[..self.profile.xdata_cdb_len()];
        ensure_safe_vendor_cdb(cdb)?;
        let data = self
            .transport
            .data_in(cdb, self.profile.read_response_len, self.timeout_s)?;
        data.get(self.profile.read_value_offset)
            .copied()
            .ok_or_else(|| {
                TransportError::Io(format!(
                    "short debug memory read at 0x{addr:04X}: got {} bytes, need index {}",
                    data.len(),
                    self.profile.read_value_offset
                ))
            })
    }

    fn write_mem8(&mut self, addr: u16, val: u8) -> Result<()> {
        let cdb = self.profile.build_write_cdb(addr, val);
        let cdb = &cdb[..self.profile.xdata_cdb_len()];
        ensure_safe_vendor_cdb(cdb)?;
        self.transport.no_data(cdb, self.timeout_s)
    }
}
