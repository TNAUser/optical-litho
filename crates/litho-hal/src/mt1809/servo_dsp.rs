//! MT1809 Servo DSP 16-bit 桥接（`MMIO[0x5500..0x551F]`）与硬件 RF/Beta 光学扫描引擎（`MMIO[0x5212..0x5216]`）。

use litho_transport::DebugMemoryBus;
use serde::{Deserialize, Serialize};

use crate::mt1809::regs::*;
use crate::{HalError, Result};

/// DSP 状态位轮询最大重试次数。
const DSP_POLL_MAX_ITERS: usize = 64;
/// RF 包络 FIFO 就绪位轮询最大重试次数。
const RF_POLL_MAX_ITERS: usize = 64;

/// `MMIO[0x5215]` RF 包络引擎介质模式。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RfEnvelopeMode {
    /// DVD-R / DVD-RW（`MMIO[0x5215] = 0x03`）。
    #[default]
    DvdMinusR,
    /// DVD+R / DVD+RW（`MMIO[0x5215] = 0x01`）。
    DvdPlusR,
    /// 自定义原始模式字节。
    Raw(u8),
}

impl RfEnvelopeMode {
    pub fn as_u8(self) -> u8 {
        match self {
            Self::DvdMinusR => 0x03,
            Self::DvdPlusR => 0x01,
            Self::Raw(v) => v,
        }
    }
}

/// 硬件 RF 包络与 Beta 测量结果（`B06:0x4215..0x436A`）。
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RfEnvelope {
    /// Word 1：RF 上包络正峰（signed int16，正常 `> 0`）。
    pub rf_top: i16,
    /// Word 2：RF 切片中心 / 平均电平（signed int16）。
    pub rf_center: i16,
    /// Word 3：RF 下包络负谷（signed int16，正常 `< 0`）。
    pub rf_bottom: i16,
    /// RF 峰峰值振幅：`rf_top - rf_bottom`（对比度直接指标，有效阈值 `>= 200`）。
    pub rf_pp: i32,
    /// 坑点不对称度：`Beta = (rf_top + rf_bottom) / (rf_top - rf_bottom)`。
    pub beta: f64,
    /// 是否满足固件 `B06:0x42D0..0x433C` 有效性校验（`rf_top >= rf_center >= rf_bottom` 且 `rf_pp >= 200`）。
    pub valid: bool,
}

impl RfEnvelope {
    /// 按固件 `B06:0x42D0..0x433C` 规则从 3 个 16-bit 有符号字构造并计算 `RF_PP` 与 `Beta`。
    pub fn from_words(rf_top: i16, rf_center: i16, rf_bottom: i16) -> Self {
        let rf_pp = (rf_top as i32) - (rf_bottom as i32);
        let beta = if rf_pp != 0 {
            ((rf_top as i32) + (rf_bottom as i32)) as f64 / (rf_pp as f64)
        } else {
            0.0
        };
        let valid = rf_top > 0
            && rf_bottom < 0
            && rf_top >= rf_center
            && rf_center >= rf_bottom
            && rf_pp >= RF_MIN_VALID_PP;
        Self {
            rf_top,
            rf_center,
            rf_bottom,
            rf_pp,
            beta,
            valid,
        }
    }
}

fn wait_dsp_done<B: DebugMemoryBus + ?Sized>(bus: &mut B, op: &str) -> Result<()> {
    for _ in 0..DSP_POLL_MAX_ITERS {
        let status = bus.read_mem8(REG_DSP_STATUS)?;
        if (status & DSP_STATUS_DONE_BIT) != 0 {
            return Ok(());
        }
    }
    Err(HalError::Drive(format!(
        "Servo DSP {op} timeout waiting for MMIO[0x5503].bit1"
    )))
}

/// 读取常规 Servo DSP 16-bit 寄存器（`0x00..0xFF`，固件 `B03:0xF762` 协议）。
///
/// 流程：写 `MMIO[0x551D] = reg` → 轮询 `MMIO[0x5503].bit1 == 1` → 读 `MMIO[0x5502]` (Hi) + `MMIO[0x5501]` (Lo)。
pub fn read_servo_dsp<B: DebugMemoryBus + ?Sized>(bus: &mut B, reg: u8) -> Result<u16> {
    bus.write_mem8(REG_DSP_READ_TRIG, reg)?;
    wait_dsp_done(bus, "read_servo_dsp")?;
    let hi = bus.read_mem8(REG_DSP_DATA_HI)?;
    let lo = bus.read_mem8(REG_DSP_DATA_LO)?;
    Ok(u16::from_be_bytes([hi, lo]))
}

/// 读取扩展 Servo DSP 16-bit 寄存器（`0x0180..0x01FF`，传低字节 `reg_lo`，固件 `B03:0xF3EF` 协议）。
pub fn read_servo_dsp_ext<B: DebugMemoryBus + ?Sized>(bus: &mut B, reg_lo: u8) -> Result<u16> {
    bus.write_mem8(REG_DSP_READ_EXT_TRIG, reg_lo)?;
    wait_dsp_done(bus, "read_servo_dsp_ext")?;
    let hi = bus.read_mem8(REG_DSP_DATA_HI)?;
    let lo = bus.read_mem8(REG_DSP_DATA_LO)?;
    Ok(u16::from_be_bytes([hi, lo]))
}

/// 写入常规 Servo DSP 16-bit 寄存器（`0x00..0xFF`，固件 `B03:0xF1C1` 协议）。
///
/// 流程：写 `0x551A = reg`、`0x5505 = 0x01`、`0x5502 = hi`、`0x5501 = lo`、`0x5500 = 0x80` → 轮询 `0x5503.bit1 == 1`。
pub fn write_servo_dsp<B: DebugMemoryBus + ?Sized>(bus: &mut B, reg: u8, val: u16) -> Result<()> {
    let [hi, lo] = val.to_be_bytes();
    bus.write_mem8(REG_DSP_WRITE_ADDR, reg)?;
    bus.write_mem8(REG_DSP_WRITE_EN, 0x01)?;
    bus.write_mem8(REG_DSP_DATA_HI, hi)?;
    bus.write_mem8(REG_DSP_DATA_LO, lo)?;
    bus.write_mem8(REG_DSP_WRITE_TRIG, 0x80)?;
    wait_dsp_done(bus, "write_servo_dsp")
}

/// 读取 Servo DSP `0x5B`（SBAD / RF 直流反射率总光强和 ADC）。
pub fn read_sbad_dc<B: DebugMemoryBus + ?Sized>(bus: &mut B) -> Result<u16> {
    read_servo_dsp(bus, DSP_REG_SBAD_DC)
}

/// 读取 Servo DSP `0xC2`（Read Laser APC / RFDC 监视器）。
pub fn read_apc_monitor<B: DebugMemoryBus + ?Sized>(bus: &mut B) -> Result<u16> {
    read_servo_dsp(bus, DSP_REG_READ_APC)
}

/// 读取 Servo DSP `0xE6`（实时 RF/TE 包络寄存器）。
pub fn read_dsp_rf_envelope_reg<B: DebugMemoryBus + ?Sized>(bus: &mut B) -> Result<u16> {
    read_servo_dsp(bus, DSP_REG_RF_ENVELOPE)
}

/// 检查 Servo DSP `MMIO[0x5503].bit7` 聚焦/伺服锁定是否正常。
pub fn is_focus_locked<B: DebugMemoryBus + ?Sized>(bus: &mut B) -> Result<bool> {
    Ok((bus.read_mem8(REG_DSP_STATUS)? & DSP_STATUS_FOCUS_OK_BIT) != 0)
}

/// 读取 `MMIO[0x5212..0x5216]` 硬件 RF 包络与 Beta 引擎（`B06:0x4215..0x436A`）。
///
/// 流程：
/// 1. 写 `0x5215 = mode`（DVD-R 为 `0x03`，DVD+R 为 `0x01`）
/// 2. 写 `0x5212 = 0x40`（锁存并重置 FIFO 读指针）
/// 3. 轮询 `0x5216.bit3 == 1`
/// 4. 连续读取 3 组 16-bit BE（`0x5213` 高字节 + `0x5214` 低字节）→ `RF_TOP / RF_CENTER / RF_BOTTOM`
pub fn read_rf_envelope<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
    mode: RfEnvelopeMode,
) -> Result<RfEnvelope> {
    bus.write_mem8(REG_RF_MODE, mode.as_u8())?;
    bus.write_mem8(REG_RF_FIFO_CTRL, 0x40)?;

    let mut ready = false;
    for _ in 0..RF_POLL_MAX_ITERS {
        if (bus.read_mem8(REG_RF_STATUS)? & RF_STATUS_READY_BIT) != 0 {
            ready = true;
            break;
        }
    }
    if !ready {
        return Err(HalError::Drive(
            "RF envelope engine timeout waiting for MMIO[0x5216].bit3".to_string(),
        ));
    }

    let mut words = [0i16; 3];
    for slot in &mut words {
        let hi = bus.read_mem8(REG_RF_DATA_HI)?;
        let lo = bus.read_mem8(REG_RF_DATA_LO)?;
        *slot = i16::from_be_bytes([hi, lo]);
    }

    Ok(RfEnvelope::from_words(words[0], words[1], words[2]))
}
