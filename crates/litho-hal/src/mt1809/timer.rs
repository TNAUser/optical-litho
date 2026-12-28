//! MT1809 14-bit 硬件角度定时器（RAII Guard）与 3 字节极简 LPP 轮询引擎。

use std::time::{Duration, Instant};

use litho_transport::{DebugMemoryBus, Mt1809Protocol, ScsiTransport};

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
    /// Blank DVD-R sampling with independently timed USB register reads.
    UsbBlankLpp,
    /// Blank DVD-R sampling with the A814 F1/E0 snapshot firmware.
    UsbA814Snapshot,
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
    restore_exact_mux: bool,
    active: bool,
}

impl<'a, B: DebugMemoryBus + ?Sized> AngleTimerGuard<'a, B> {
    /// 备份并使能 MT1809 14-bit 硬件角度定时器。
    pub fn acquire(bus: &'a mut B) -> Result<Self> {
        Self::acquire_inner(bus, false)
    }

    pub fn acquire_idle(bus: &'a mut B) -> Result<Self> {
        Self::acquire_inner(bus, true)
    }

    fn idle_high(bus: &mut B, stage: &'static str) -> Result<u8> {
        let mode = bus.read_mem8(REG_SYNC_MODE)?;
        let high = bus.read_mem8(REG_SYNC_CNT_HI)?;
        if mode != 0 || high & 0x40 != 0 {
            return Err(HalError::TimerBusy { stage, mode, high });
        }
        Ok(high)
    }

    fn acquire_inner(bus: &'a mut B, restore_exact_mux: bool) -> Result<Self> {
        let orig_40d0 = bus.read_mem8(REG_SYNC_MUX)?;
        let orig_4825 = if restore_exact_mux {
            Self::idle_high(bus, "before sampling")?
        } else {
            bus.read_mem8(REG_SYNC_CNT_HI)?
        };
        let orig_4826 = bus.read_mem8(REG_SYNC_CNT_LO)?;

        let guard = Self {
            bus,
            orig_40d0,
            orig_4825,
            orig_4826,
            restore_exact_mux,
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
        let mux = if self.restore_exact_mux {
            self.orig_40d0
        } else {
            self.orig_40d0 & 0x9F
        };
        let stop = self.bus.write_mem8(REG_SYNC_MODE, 0);
        let restore_mux = self.bus.write_mem8(REG_SYNC_MUX, mux);
        let restore_hi = self.bus.write_mem8(REG_SYNC_CNT_HI, self.orig_4825);
        let restore_lo = self.bus.write_mem8(REG_SYNC_CNT_LO, self.orig_4826);
        stop.and(restore_mux).and(restore_hi).and(restore_lo)?;
        if self.restore_exact_mux {
            Self::idle_high(self.bus, "after restoration")?;
        }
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

// The USB bridge services each XDATA read separately. At 529.2 kHz the
// counter can advance several high bytes between commands.
struct TimedByte {
    value: u8,
    midpoint_s: f64,
    duration_s: f64,
}

fn read_timed(bus: &mut (impl DebugMemoryBus + ?Sized), epoch: Instant, addr: u16) -> Result<TimedByte> {
    let before = epoch.elapsed().as_secs_f64();
    let value = bus.read_mem8(addr)?;
    let after = epoch.elapsed().as_secs_f64();
    Ok(TimedByte { value, midpoint_s: (before + after) / 2.0, duration_s: after - before })
}

fn usb_timer_ticks(before: &TimedByte, low: &TimedByte, after: &TimedByte) -> Option<f64> {
    let first = before.value & 0x3f;
    let last = after.value & 0x3f;
    // The timer stops at 0x3fff until the next index pulse.
    if last < first || last == 0x3f || before.value & after.value & 0x40 == 0 {
        return None;
    }
    let elapsed = after.midpoint_s - before.midpoint_s;
    let delta = f64::from(last - first) * 256.0;
    if elapsed <= 0.0 || (delta - elapsed * SYNC_TIMER_HZ).abs() > 730.0 {
        return None;
    }
    let estimated = f64::from(first) * 256.0 + 127.5
        + delta * (low.midpoint_s - before.midpoint_s) / elapsed;
    let low = f64::from(low.value);
    let ticks = low + ((estimated - low) / 256.0).round() * 256.0;
    (0.0..16383.0).contains(&ticks).then_some(ticks)
}

pub(crate) fn sample_window_usb<B: DebugMemoryBus + ?Sized>(
    bus: &mut B,
    epoch: Instant,
    fg: u16,
    mut psn: u32,
    window: Duration,
    max_samples: usize,
) -> Result<Vec<TrackingSample>> {
    let rpm = fg_period_to_rpm(fg);
    let ticks_per_rev = SYNC_TIMER_HZ * 60.0 / rpm;
    let deadline = Instant::now() + window;
    let mut last_psn_time = epoch.elapsed().as_secs_f64();
    let mut samples = Vec::new();
    while Instant::now() < deadline && samples.len() < max_samples {
        let position = read_timed(bus, epoch, REG_LPP_PSN_LO)?;
        let advance = position.value.wrapping_sub(psn as u8);
        if advance > 0x60 || position.midpoint_s - last_psn_time > 0.050 {
            (last_psn_time, psn) = read_lpp_psn_safe(bus, epoch, 5)?;
            continue;
        }
        psn += u32::from(advance);
        last_psn_time = position.midpoint_s;

        let before = read_timed(bus, epoch, REG_SYNC_CNT_HI)?;
        let low = read_timed(bus, epoch, REG_SYNC_CNT_LO)?;
        let after = read_timed(bus, epoch, REG_SYNC_CNT_HI)?;
        if [position.duration_s, before.duration_s, low.duration_s, after.duration_s]
            .into_iter().any(|duration| duration > 0.0025) || !is_valid_lpp_psn(psn)
        {
            continue;
        }
        if let Some(ticks) = usb_timer_ticks(&before, &low, &after) {
            let at_position = ticks - (low.midpoint_s - position.midpoint_s) * SYNC_TIMER_HZ;
            samples.push(TrackingSample {
                timestamp_s: position.midpoint_s,
                psn,
                rpm,
                angle_frac: at_position.rem_euclid(ticks_per_rev) / ticks_per_rev,
            });
        }
    }
    Ok(samples)
}

const A814_SNAPSHOT_CDB: [u8; 10] = [0xF1, 0xE0, 0, 0, 0, 0, 0, 0, 12, 0];

fn a814_tracking_sample(
    reply: &[u8],
    timestamp_s: f64,
    ticks_per_rev: f64,
) -> Result<Option<TrackingSample>> {
    let [b'A', b'8', psn_hi, psn_mid, psn_lo, timer_hi, timer_lo, fg_hi, fg_lo, flags, 1, 0] =
        *reply
    else {
        return Err(HalError::Drive("expected an A814 F1/E0 snapshot v1 reply".into()));
    };
    let psn = u32::from_be_bytes([0, psn_hi, psn_mid, psn_lo]);
    let raw_timer = u16::from_be_bytes([timer_hi, timer_lo]);
    let ticks = raw_timer & 0x3FFF;
    let fg = u16::from_be_bytes([fg_hi, fg_lo]) & 0x7FFF;
    // The timer is zero before the first index and saturates before the next index.
    if flags != 0
        || !is_valid_lpp_psn(psn)
        || !is_valid_fg(fg)
        || raw_timer & 0x4000 == 0
        || ticks == 0
        || ticks == 0x3FFF
    {
        return Ok(None);
    }
    Ok(Some(TrackingSample {
        timestamp_s,
        psn,
        rpm: fg_period_to_rpm(fg),
        angle_frac: (f64::from(ticks) / ticks_per_rev).rem_euclid(1.0),
    }))
}

pub(crate) fn sample_window_a814<T: ScsiTransport>(
    proto: &mut Mt1809Protocol<T>,
    epoch: Instant,
    fg: u16,
    window: Duration,
    max_samples: usize,
) -> Result<Vec<TrackingSample>> {
    let ticks_per_rev = SYNC_TIMER_HZ * 60.0 / fg_period_to_rpm(fg);
    let deadline = Instant::now() + window;
    let mut samples = Vec::new();
    while Instant::now() < deadline && samples.len() < max_samples {
        let start = epoch.elapsed().as_secs_f64();
        let reply = proto.transport_mut().data_in(&A814_SNAPSHOT_CDB, 12, 15)?;
        let end = epoch.elapsed().as_secs_f64();
        // USB time is used only to count revolutions between hardware phase reads.
        if let Some(sample) = a814_tracking_sample(&reply, (start + end) / 2.0, ticks_per_rev)? {
            if end - start <= 0.0025 {
                samples.push(sample);
            }
        }
    }
    Ok(samples)
}

#[cfg(test)]
mod usb_tests {
    use super::*;

    #[test]
    fn busy_timer_is_never_overwritten() {
        use litho_transport::mock::MockScsiTransport;
        for (mode, high) in [(3, 0), (0, 0x40)] {
            let mock = MockScsiTransport::from_queue(
                [0x10, mode, high].map(|v| Ok(vec![0, 0, 0, v])),
            );
            let mut proto = Mt1809Protocol::new(mock);
            assert!(matches!(
                AngleTimerGuard::acquire_idle(&mut proto),
                Err(HalError::TimerBusy { mode: m, high: h, .. }) if (m, h) == (mode, high)
            ));
            assert!(proto.transport().history().iter().all(|op| op.cdb[1] == 2));
        }
    }

    #[test]
    fn check_idle_after_usb_timer_restore() {
        use litho_transport::mock::MockScsiTransport;
        for high in [0, 0x40] {
            let replies = [0x10, 0, 0, 0].map(|v| Ok(vec![0, 0, 0, v]));
            let writes = (0..9).map(|_| Ok(vec![]));
            let check = [0, high].map(|v| Ok(vec![0, 0, 0, v]));
            let mock = MockScsiTransport::from_queue(replies.into_iter().chain(writes).chain(check));
            let mut proto = Mt1809Protocol::new(mock);
            let result = AngleTimerGuard::acquire_idle(&mut proto).unwrap().release();
            if high == 0 {
                result.unwrap();
            } else {
                assert!(matches!(result, Err(HalError::TimerBusy { stage: "after restoration", .. })));
            }
        }
    }

    fn read(value: u8, midpoint_s: f64) -> TimedByte {
        TimedByte { value, midpoint_s, duration_s: 0.001 }
    }

    #[test]
    fn a814_snapshot_rejects_saturation_unlock_and_unstable_reads() {
        let mut reply = [b'A', b'8', 3, 0x40, 0x50, 0x52, 0x34, 0x95, 0xAC, 0, 1, 0];
        let sample = a814_tracking_sample(&reply, 1.0, 22_000.0).unwrap().unwrap();
        assert_eq!(sample.psn, 0x034050);
        assert!(sample.rpm > 1400.0 && sample.rpm < 1450.0);
        reply[9] = 1;
        assert!(a814_tracking_sample(&reply, 1.0, 22_000.0).unwrap().is_none());
        reply[9] = 0;
        reply[5..7].copy_from_slice(&0x7FFFu16.to_be_bytes());
        assert!(a814_tracking_sample(&reply, 1.0, 22_000.0).unwrap().is_none());
        reply[5..7].fill(0);
        assert!(a814_tracking_sample(&reply, 1.0, 22_000.0).unwrap().is_none());
        assert!(a814_tracking_sample(&reply[..11], 1.0, 22_000.0).is_err());
    }

    #[test]
    fn usb_timer_spans_multiple_high_bytes_and_rejects_clip_or_reset() {
        let before = read(0x50, 0.0);
        let low = read(0x89, 0.001);
        assert_eq!(usb_timer_ticks(&before, &low, &read(0x54, 0.002)), Some(0x1289 as f64));
        assert_eq!(usb_timer_ticks(&before, &low, &read(0x7f, 0.002)), None);
        assert_eq!(usb_timer_ticks(&read(0x7e, 0.0), &low, &read(0x41, 0.002)), None);
    }
}
