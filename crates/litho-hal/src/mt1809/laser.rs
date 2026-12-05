//! MT1809 零并发冲突激光功率调制、R-OPC 关闭、写策略重定向与强制 CLV 倍速控制。
//!
//! 所有写操作默认受 [`LaserControlPolicy`] 安全开关保护（默认禁止实时功率/策略写操作），
//! 需上层显式调用 `enable_live_write_modulation()` 后方可执行。

use litho_transport::DebugMemoryBus;
use serde::{Deserialize, Serialize};

use crate::mt1809::regs::*;
use crate::{HalError, Result};

/// 轮询 `XDATA[0x8A27] != 0x00` 确认 8051 已完成原子刷新时的默认最大重试次数。
const POWER_ACK_MAX_ITERS: usize = 128;

/// 激光/策略写操作安全开关配置。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LaserControlPolicy {
    /// 是否允许执行在线激光功率调制 / R-OPC 关闭 / 策略重定向等写入操作（默认 `false`）。
    pub allow_live_write_modulation: bool,
    /// 允许写入 Servo DSP `0xCA` / `0xCC` 的 15-bit DAC 硬上限（默认 `0x7F00`）。
    pub max_dac: u16,
}

impl Default for LaserControlPolicy {
    fn default() -> Self {
        Self {
            allow_live_write_modulation: false,
            max_dac: MAX_WRITE_POWER_DAC,
        }
    }
}

impl LaserControlPolicy {
    pub fn ensure_write_allowed(&self, op: &str) -> Result<()> {
        if !self.allow_live_write_modulation {
            return Err(HalError::Drive(format!(
                "SAFETY LOCK: '{op}' blocked because allow_live_write_modulation is false"
            )));
        }
        Ok(())
    }

    pub fn clamp_dac(&self, value: u16) -> u16 {
        value.min(self.max_dac.min(MAX_WRITE_POWER_DAC))
    }
}

/// 刻录期间的实时写入 PSN 双通道读数。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LiveWritePsn {
    /// 硬件写通道同步 PSN（`MMIO[0x4580..0x4582]`）。
    pub hw_psn: u32,
    /// 8051 固件主循环写入 PSN（`XDATA[0x8A0F..0x8A11]`）。
    pub fw_psn: u32,
}

/// 免刷机强制恒定 CLV 写倍速档位（`B15:0xF395..0xF3AC` 原厂标准值）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ClvWriteSpeed {
    /// 2x CLV（`0x842B=0x00, 0x842C=0x02, max_speed=0x02`）。
    X2,
    /// 4x CLV（`0x842B=0x00, 0x842C=0x04, max_speed=0x04`）。
    X4,
    /// 6x CLV（`0x842B=0x00, 0x842C=0x0C, max_speed=0x06`）。
    X6,
}

impl ClvWriteSpeed {
    pub fn bitmap_lo(self) -> u8 {
        match self {
            Self::X2 => 0x02,
            Self::X4 => 0x04,
            Self::X6 => 0x0C,
        }
    }

    pub fn speed_x(self) -> u8 {
        match self {
            Self::X2 => 0x02,
            Self::X4 => 0x04,
            Self::X6 => 0x06,
        }
    }
}

/// 当前盘片在固件 XDATA 中缓存的 MID 策略索引与 6 字节倍速描述符（纯只读）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct DiscStrategyDescriptor {
    pub disc_idx: u8,
    pub speed_class: u8,
    pub cached_disc_idx: u8,
    pub cached_speed_class: u8,
    pub descriptor: [u8; 6],
    pub max_speed_x: u8,
}

/// WSG 脉宽硬件寄存器快照（纯只读，供基线记录与微调参考）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct WsgPulseSnapshot {
    /// `MMIO[0x5015..0x501E]`（10 字节分档 Mark 脉宽）。
    pub mark_regs: [u8; 10],
    /// `MMIO[0x5025, 0x5026, 0x5029, 0x502A, 0x502B, 0x502C, 0x502D, 0x502E]`。
    pub core_regs: [u8; 8],
}

fn read_u24_be<B: DebugMemoryBus + ?Sized>(bus: &mut B, base: u16) -> Result<u32> {
    let b0 = bus.read_mem8(base)? as u32;
    let b1 = bus.read_mem8(base.wrapping_add(1))? as u32;
    let b2 = bus.read_mem8(base.wrapping_add(2))? as u32;
    Ok((b0 << 16) | (b1 << 8) | b2)
}

fn write_u16_be<B: DebugMemoryBus + ?Sized>(bus: &mut B, base: u16, val: u16) -> Result<()> {
    let [hi, lo] = val.to_be_bytes();
    bus.write_mem8(base, hi)?;
    bus.write_mem8(base.wrapping_add(1), lo)?;
    Ok(())
}

/// 关闭运行期 R-OPC 自动功率补偿，使 `B16:0x7E19` 成为纯 NO-OP。
///
/// 写入：`0x8CB2=0x01`、`0x8562|=0x20`、`0x85EC..85ED=0`、`0x8011..8012=0`。
pub fn disable_ropc<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
    policy: LaserControlPolicy,
) -> Result<()> {
    policy.ensure_write_allowed("disable_ropc")?;
    bus.write_mem8(XDATA_ROPC_DISABLE_FLAG, 0x01)?;
    let flags = bus.read_mem8(XDATA_WRITE_CTRL_FLAGS)?;
    bus.write_mem8(XDATA_WRITE_CTRL_FLAGS, flags | 0x20)?;
    write_u16_be(bus, XDATA_ROPC_STEP_A_HI, 0)?;
    write_u16_be(bus, XDATA_ROPC_STEP_B_HI, 0)?;
    Ok(())
}

/// 零并发冲突原子设置写功率（`bias` → `0x8441:42` → DSP `0xCA`，`peak` → `0x839A:9B` → DSP `0xCC`）。
///
/// 写入目标 16-bit DAC 值后，向 `XDATA[0x8A27]` 写入 `0x00` 触发 8051 主循环（`B16:0x972C`）自动刷新。
/// 若 `wait_ack = true`，将轮询直至 `XDATA[0x8A27] != 0x00`（8051 刷新完毕并回写当前 `0x8A0F`）。
/// 返回实际经安全上限钳位后的 `(clamped_bias, clamped_peak)`。
pub fn set_write_power_atomic<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
    policy: LaserControlPolicy,
    bias: u16,
    peak: u16,
    wait_ack: bool,
) -> Result<(u16, u16)> {
    policy.ensure_write_allowed("set_write_power_atomic")?;
    let clamped_bias = policy.clamp_dac(bias);
    let clamped_peak = policy.clamp_dac(peak);

    write_u16_be(bus, XDATA_WRITE_BIAS_HI, clamped_bias)?;
    write_u16_be(bus, XDATA_WRITE_PEAK_HI, clamped_peak)?;
    bus.write_mem8(XDATA_POWER_REFRESH_TRIG, 0x00)?;

    if wait_ack {
        let mut acked = false;
        for _ in 0..POWER_ACK_MAX_ITERS {
            if bus.read_mem8(XDATA_POWER_REFRESH_TRIG)? != 0x00 {
                acked = true;
                break;
            }
        }
        if !acked {
            return Err(HalError::Drive(
                "timeout waiting for 8051 atomic power refresh ack (XDATA[0x8A27] != 0x00)"
                    .to_string(),
            ));
        }
    }

    Ok((clamped_bias, clamped_peak))
}

/// 读取当前实时写入 PSN（同时返回硬件 `MMIO[0x4580..0x4582]` 与固件 `XDATA[0x8A0F..0x8A11]`）。
pub fn read_live_write_psn<B: DebugMemoryBus + ?Sized>(bus: &mut B) -> Result<LiveWritePsn> {
    let hw_psn = read_u24_be(bus, REG_WRITE_PSN_HI)?;
    let fw_psn = read_u24_be(bus, XDATA_FW_WRITE_PSN_HI)?;
    Ok(LiveWritePsn { hw_psn, fw_psn })
}

/// 免刷机强制锁定恒定 CLV 倍速（如 4x CLV：`0x842B=0x00, 0x842C=0x04, 0x8FC5/0x840F/0x8EE1=0x04`）。
pub fn force_clv_speed<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
    policy: LaserControlPolicy,
    speed: ClvWriteSpeed,
) -> Result<()> {
    policy.ensure_write_allowed("force_clv_speed")?;
    bus.write_mem8(XDATA_DESC_B0_SPEED_HI, 0x00)?;
    bus.write_mem8(XDATA_DESC_B1_SPEED_LO, speed.bitmap_lo())?;
    let sx = speed.speed_x();
    bus.write_mem8(XDATA_MAX_SPEED_A, sx)?;
    bus.write_mem8(XDATA_MAX_SPEED_B, sx)?;
    bus.write_mem8(XDATA_MAX_SPEED_C, sx)?;
    Ok(())
}

/// 便捷接口：强制全盘恒定 4x CLV。
pub fn force_4x_clv<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
    policy: LaserControlPolicy,
) -> Result<()> {
    force_clv_speed(bus, policy, ClvWriteSpeed::X4)
}

/// 免刷机重写当前盘片策略索引 `XDATA[0x84E4]`（如 `0x03` = `MCC 03RG20`，`0x02` = `TYG03`）。
///
/// 开刻进入 OPC/WSR 准备阶段时，固件 `B22:0x7983` 检测到 `0x84E4 != 0x860D` 将自动重载对应表。
pub fn override_disc_idx<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
    policy: LaserControlPolicy,
    disc_idx: u8,
) -> Result<()> {
    policy.ensure_write_allowed("override_disc_idx")?;
    bus.write_mem8(XDATA_DISC_IDX, disc_idx)?;
    Ok(())
}

/// 纯只读读取当前盘片的 MID 策略索引与 6 字节倍速描述符。
pub fn read_disc_descriptor<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
) -> Result<DiscStrategyDescriptor> {
    let disc_idx = bus.read_mem8(XDATA_DISC_IDX)?;
    let speed_class = bus.read_mem8(XDATA_SPEED_CLASS)?;
    let cached_disc_idx = bus.read_mem8(XDATA_CACHED_DISC_IDX)?;
    let cached_speed_class = bus.read_mem8(XDATA_CACHED_SPEED_CLASS)?;
    let descriptor = [
        bus.read_mem8(XDATA_DESC_B0_SPEED_HI)?,
        bus.read_mem8(XDATA_DESC_B1_SPEED_LO)?,
        bus.read_mem8(XDATA_DESC_B2_CAP1)?,
        bus.read_mem8(XDATA_DESC_B3_CAP2)?,
        bus.read_mem8(XDATA_DESC_B4_WSG_MODE)?,
        bus.read_mem8(XDATA_DESC_B5_STEP_MAP)?,
    ];
    let max_speed_x = bus.read_mem8(XDATA_MAX_SPEED_A)?;
    Ok(DiscStrategyDescriptor {
        disc_idx,
        speed_class,
        cached_disc_idx,
        cached_speed_class,
        descriptor,
        max_speed_x,
    })
}

/// 纯只读抓取 WSG 脉宽硬件寄存器基线快照（`0x5015..0x501E` 与 `0x5025..0x502E`）。
pub fn read_wsg_pulse_snapshot<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
) -> Result<WsgPulseSnapshot> {
    let mut mark_regs = [0u8; 10];
    for (i, slot) in mark_regs.iter_mut().enumerate() {
        *slot = bus.read_mem8(REG_WSG_MARK_BASE + i as u16)?;
    }
    let mut core_regs = [0u8; 8];
    for (i, &addr) in REG_WSG_CORE_REGS.iter().enumerate() {
        core_regs[i] = bus.read_mem8(addr)?;
    }
    Ok(WsgPulseSnapshot {
        mark_regs,
        core_regs,
    })
}

/// 对 `MMIO[0x5036]` 执行一次读-写原值硬件锁存（`B15:0x5AEB`）。
pub fn latch_wsg_strobe<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
    policy: LaserControlPolicy,
) -> Result<()> {
    policy.ensure_write_allowed("latch_wsg_strobe")?;
    let val = bus.read_mem8(REG_WSG_STROBE)?;
    bus.write_mem8(REG_WSG_STROBE, val)?;
    Ok(())
}
