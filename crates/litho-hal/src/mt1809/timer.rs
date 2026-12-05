//! MT1809 14-bit 硬件角度定时器（RAII Guard）与 3 字节极简 LPP 轮询引擎。

use std::time::{Duration, Instant};

use litho_transport::DebugMemoryBus;

use crate::mt1809::regs::*;
use crate::{HalError, Result, TrackingSample};

/// 循轨采样模式。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SampleMode {
    /// 空白 DVD-R 最优 3 字节极简轮询（`0x564D` + `0x4825:0x4826`）+ `529.2 kHz` 时间戳对齐外推。
    #[default]
    BlankFast3Byte,
    /// 已刻盘逐扇区模式（同样采用 3 字节极速轮询 `0x564D` + `0x4825:0x4826` + `529.2 kHz` 时间戳对齐与 `fg0/fg1` 首尾平均，遇跳变自动 24-bit 重同步）。
    Full24BitLpp,
}

/// 14-bit 硬件角度定时器 RAII 守护对象（`0x40D0`, `0x4825`, `0x4826`, `0x482E`）。
///
/// - 构造时备份原寄存器值并启动 `529,200 Hz` 单圈自动归零计数模式；
/// - `Drop` 时无条件自动恢复原寄存器（忽略 Drop 期间 I/O 错误，绝不 panic）。
pub struct AngleTimerGuard<'a, B: DebugMemoryBus + ?Sized> {
    bus: &'a mut B,
    orig_40d0: u8,
    orig_4825: u8,
    orig_4826: u8,
    active: bool,
}

impl<'a, B: DebugMemoryBus + ?Sized> AngleTimerGuard<'a, B> {
    /// 备份并使能 MT1809 14-bit 硬件角度定时器。
    pub fn acquire(bus: &'a mut B) -> Result<Self> {
        let orig_40d0 = bus.read_mem8(REG_SYNC_MUX)?;
        let orig_4825 = bus.read_mem8(REG_SYNC_CNT_HI)?;
        let orig_4826 = bus.read_mem8(REG_SYNC_CNT_LO)?;

        let guard = Self {
            bus,
            orig_40d0,
            orig_4825,
            orig_4826,
            active: true,
        };

        guard.bus.write_mem8(REG_SYNC_MUX, orig_40d0 | 0x60)?;
        guard.bus.write_mem8(REG_SYNC_CNT_HI, 0x3F)?;
        guard.bus.write_mem8(REG_SYNC_CNT_LO, 0xFF)?;
        guard.bus.write_mem8(REG_SYNC_MODE, 0x03)?;
        guard.bus.write_mem8(REG_SYNC_CNT_HI, 0x7F)?; // Arm bit6

        Ok(guard)
    }

    /// 借用底层调试总线以在定时器开启期间执行采样。
    pub fn bus(&mut self) -> &mut B {
        self.bus
    }

    /// 显式释放并返回恢复阶段可能出现的错误（如果不调用，则由 `Drop` 自动静默恢复）。
    pub fn release(mut self) -> Result<()> {
        self.active = false;
        self.restore_inner()
    }

    fn restore_inner(&mut self) -> Result<()> {
        self.bus.write_mem8(REG_SYNC_MODE, 0x00)?;
        self.bus.write_mem8(REG_SYNC_MUX, self.orig_40d0 & 0x9F)?;
        self.bus.write_mem8(REG_SYNC_CNT_HI, self.orig_4825)?;
        self.bus.write_mem8(REG_SYNC_CNT_LO, self.orig_4826)?;
        Ok(())
    }
}

impl<B: DebugMemoryBus + ?Sized> Drop for AngleTimerGuard<'_, B> {
    fn drop(&mut self) {
        if self.active {
            self.active = false;
            let _ = self.restore_inner();
        }
    }
}

/// 读取 15-bit 主轴 FG 周期（`0x51E1[6:0]:0x51E2`）。
pub fn read_fg_period<B: DebugMemoryBus + ?Sized>(bus: &mut B) -> Result<u16> {
    let hi = (bus.read_mem8(REG_FG_PERIOD_HI)? & 0x7F) as u16;
    let lo = bus.read_mem8(REG_FG_PERIOD_LO)? as u16;
    Ok((hi << 8) | lo)
}

/// 将 `fg_period` 换算为瞬时转速（RPM）；停转或无效时返回 `0.0`。
#[inline]
pub fn fg_period_to_rpm(fg_period: u16) -> f64 {
    if fg_period > 0 && fg_period < FG_STOPPED_VALUE {
        FG_RPM_NUMERATOR / (fg_period as f64)
    } else {
        0.0
    }
}

/// 防进位撕裂读取 14-bit 硬件角度定时器（`0x4825[5:0]:0x4826`），并精确返回生效 `(hi, lo)` 读窗口中点时间戳。
pub fn read_sync_timer14_timed<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
    epoch: Instant,
) -> Result<(f64, u16)> {
    let t_start = epoch.elapsed().as_secs_f64();
    let mut hi = bus.read_mem8(REG_SYNC_CNT_HI)? & 0x3F;
    let mut lo = bus.read_mem8(REG_SYNC_CNT_LO)?;
    let t_after_lo = epoch.elapsed().as_secs_f64();
    let mut t_mid = 0.5 * (t_start + t_after_lo);

    if !(16..=240).contains(&lo) {
        let t_before_hi2 = t_after_lo;
        let hi2 = bus.read_mem8(REG_SYNC_CNT_HI)? & 0x3F;
        if hi2 != hi {
            lo = bus.read_mem8(REG_SYNC_CNT_LO)?;
            let t_after_lo2 = epoch.elapsed().as_secs_f64();
            hi = hi2;
            t_mid = 0.5 * (t_before_hi2 + t_after_lo2);
        }
    }
    Ok((t_mid, ((hi as u16) << 8) | (lo as u16)))
}

/// 防进位撕裂读取 14-bit 硬件角度定时器（`0x4825[5:0]:0x4826`）。
pub fn read_sync_timer14<B: DebugMemoryBus + ?Sized>(bus: &mut B) -> Result<u16> {
    let mut hi = bus.read_mem8(REG_SYNC_CNT_HI)? & 0x3F;
    let mut lo = bus.read_mem8(REG_SYNC_CNT_LO)?;
    if !(16..=240).contains(&lo) {
        let hi2 = bus.read_mem8(REG_SYNC_CNT_HI)? & 0x3F;
        if hi2 != hi {
            lo = bus.read_mem8(REG_SYNC_CNT_LO)?;
            hi = hi2;
        }
    }
    Ok(((hi as u16) << 8) | (lo as u16))
}

/// 防进位撕裂读取 24-bit LPP PSN（`0x564B..0x564D`），返回 `(中点时间戳_s, psn)`。
pub fn read_lpp_psn_safe<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
    epoch: Instant,
    max_retries: usize,
) -> Result<(f64, u32)> {
    for _ in 0..max_retries.max(1) {
        let t1 = epoch.elapsed().as_secs_f64();
        let p0 = bus.read_mem8(REG_LPP_PSN_HI)?;
        let p1 = bus.read_mem8(REG_LPP_PSN_MID)?;
        let p2 = bus.read_mem8(REG_LPP_PSN_LO)?;
        let p1_chk = bus.read_mem8(REG_LPP_PSN_MID)?;
        let t2 = epoch.elapsed().as_secs_f64();
        if p1 == p1_chk {
            let psn = ((p0 as u32) << 16) | ((p1 as u32) << 8) | (p2 as u32);
            return Ok((0.5 * (t1 + t2), psn));
        }
    }
    Err(HalError::Drive(
        "LPP PSN carry-tear retry limit exceeded".to_string(),
    ))
}

/// 3 字节极简轮询：`LPP_LO (0x564D)` + `14-bit Timer (0x4825:0x4826)` 及其各自精确中点时间戳。
pub fn read_lpp_lo_and_timer14<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
    epoch: Instant,
) -> Result<(f64, u8, f64, u16)> {
    let t0 = epoch.elapsed().as_secs_f64();
    let lpp_lo = bus.read_mem8(REG_LPP_PSN_LO)?;
    let t1 = epoch.elapsed().as_secs_f64();
    let (t_v, v14) = read_sync_timer14_timed(bus, epoch)?;
    Ok((0.5 * (t0 + t1), lpp_lo, t_v, v14))
}

#[inline]
pub fn is_valid_fg(fg: u16) -> bool {
    fg > 100 && fg < FG_STOPPED_VALUE
}

#[inline]
pub fn is_valid_lpp_psn(psn: u32) -> bool {
    (VALID_LPP_PSN_MIN..=VALID_LPP_PSN_MAX).contains(&psn)
}

/// 在已开启 14-bit 定时器的前提下，执行空白盘 3 字节极简轮询采样窗口（对齐 `529,200.0 Hz`）。
pub fn sample_window_fast_3byte<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
    epoch: Instant,
    fg0: u16,
    mut psn_cur: u32,
    window: Duration,
    max_samples: usize,
) -> Result<Vec<TrackingSample>> {
    let rpm0 = fg_period_to_rpm(fg0);
    if rpm0 <= 0.0 {
        return Err(HalError::Drive(format!("invalid initial FG period: 0x{fg0:04X}")));
    }
    let n_rev = SYNC_TIMER_HZ / (rpm0 / 60.0);
    let mut prev_lo = (psn_cur & 0xFF) as u8;
    let mut raw = Vec::new();
    let deadline = Instant::now() + window;

    while Instant::now() < deadline && raw.len() < max_samples {
        let (t_p, lo_now, t_v, v14) = read_lpp_lo_and_timer14(bus, epoch)?;
        let d_lo = lo_now.wrapping_sub(prev_lo);
        if d_lo <= 0x60 {
            psn_cur = psn_cur.wrapping_add(d_lo as u32);
            prev_lo = lo_now;
        } else {
            // 罕见回跳或跨字节异常：立即重同步完整 24-bit LPP PSN
            let (_, resync_psn) = read_lpp_psn_safe(bus, epoch, 5)?;
            psn_cur = resync_psn;
            prev_lo = (psn_cur & 0xFF) as u8;
            continue;
        }
        if is_valid_lpp_psn(psn_cur) {
            let dt = t_v - t_p;
            let v_aligned = (v14 as f64 - dt * SYNC_TIMER_HZ).rem_euclid(n_rev);
            raw.push(TrackingSample {
                timestamp_s: t_p,
                psn: psn_cur,
                rpm: rpm0,
                angle_frac: v_aligned / n_rev,
            });
        }
    }

    // 窗口结束补采一次 fg1，对全窗口做首尾平均转速比例修正（与 mt1809-litho 一致）
    let fg1 = read_fg_period(bus)?;
    if is_valid_fg(fg1) && !raw.is_empty() {
        let fg_avg = (fg0 as u32 + fg1 as u32).div_ceil(2) as u16;
        if fg_avg != fg0 {
            let rpm_avg = fg_period_to_rpm(fg_avg);
            let n_rev_avg = SYNC_TIMER_HZ / (rpm_avg / 60.0);
            let scale = n_rev / n_rev_avg;
            for s in &mut raw {
                s.rpm = rpm_avg;
                s.angle_frac = (s.angle_frac * scale).rem_euclid(1.0);
            }
        }
    }

    Ok(raw)
}

/// 在已开启 14-bit 定时器的前提下，执行已刻盘逐扇区采样窗口。
///
/// 先读取一次完整 24-bit `0x564B..0x564D` 锚定初始 PSN，随后统一复用
/// [`sample_window_fast_3byte`]（3 字节极速轮询 + `529.2 kHz` 精确时间戳对齐 + `fg0/fg1` 首尾转速平均），
/// 彻底消除旧版 8 字节夹逼带来的非对称时间偏移。
pub fn sample_window_full_24bit<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
    epoch: Instant,
    fg0: u16,
    window: Duration,
    max_samples: usize,
) -> Result<Vec<TrackingSample>> {
    let (_, psn0) = read_lpp_psn_safe(bus, epoch, 5)?;
    sample_window_fast_3byte(bus, epoch, fg0, psn0, window, max_samples)
}
