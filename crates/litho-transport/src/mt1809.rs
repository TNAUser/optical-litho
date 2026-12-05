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

/// 可替换的芯片底层内存/MMIO 调试指令映射描述。
///
/// 通过替换该映射，可在不改动上层驱动的前提下快速兼容同系但 Opcode/CDB 布局略有不同的光驱固件。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DebugCdbProfile {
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
        read_opcode: 0xF1,
        read_subcmd: 0x02,
        read_response_len: 4,
        read_value_offset: 3,
        write_opcode: 0xF1,
        write_subcmd: 0x01,
        write_value_cdb_offset: 9,
        read_scsi_return_flag: 0x01,
    };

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
}

impl<T: ScsiTransport> DebugMemoryBus for Mt1809Protocol<T> {
    fn read_mem8(&mut self, addr: u16) -> Result<u8> {
        let cdb = self.profile.build_read_cdb(addr);
        ensure_safe_vendor_cdb(&cdb)?;
        let data = self
            .transport
            .data_in(&cdb, self.profile.read_response_len, self.timeout_s)?;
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
        ensure_safe_vendor_cdb(&cdb)?;
        self.transport.no_data(&cdb, self.timeout_s)
    }
}
