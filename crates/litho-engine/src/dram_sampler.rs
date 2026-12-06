//! 基于定制固件 `0xF1 0xE1` + `0xF1 0x06` 片上 DRAM 高速录波的免刻录标定适配器。
//!
//! 特点：
//! - 严格复用 `Mt1809Drive::record_dram_waveform`（内置 `[0x14_8000, 0x14_C000]` 黄金安全区硬边界与 2D LUT 互斥检查）；
//! - 在 8051 芯片内部连续等间隔录波，彻底消除 Windows 线程调度与 SCSI RTT 抖动；
//! - 完整实现 `CalibrationHal`，可直接无缝传入 `calibrate_disc(...)`。

use std::thread;
use std::time::{Duration, Instant};

use litho_hal::mt1809::regs::{DEFAULT_SAFE_DRAM_BASE, FG_RPM_NUMERATOR, SYNC_TIMER_HZ};
use litho_hal::{CalibrationHal, Mt1809Drive, Result, TrackingSample};
use litho_transport::{DramWaveformSample, ScsiTransport};

/// 单批 DRAM 录波点数（`1000 × 16 B = 16,000 B`，严格落在 `0x148000..0x14BFFF` 16 KB 黄金安全区内）。
pub const DRAM_CALIB_SAMPLE_COUNT: u16 = 1000;

/// 实测 `0xF1 0xE1` 基础单点采样周期（约 `94 µs` @ `delay_ticks = 0`）。
const BASE_SAMPLE_US: f64 = 94.0;
/// 实测每增加 `1` 个 `delay_tick` 增加的单点耗时（约 `9.6 µs`）。
const PER_TICK_US: f64 = 9.6;

/// 根据目标采样窗口时长与点数自动计算 `0xF1 0xE1` 的 `delay_ticks`（`0..=255`）。
pub fn compute_delay_ticks(window_s: f64, sample_count: u16) -> u8 {
    let n = sample_count.max(1) as f64;
    let target_us_per_sample = (window_s.max(0.05) * 1_000_000.0) / n;
    if target_us_per_sample <= BASE_SAMPLE_US {
        return 0;
    }
    let ticks = ((target_us_per_sample - BASE_SAMPLE_US) / PER_TICK_US).round();
    ticks.clamp(0.0, 255.0) as u8
}

/// 将片上 DRAM 高速录波的原始 `DramWaveformSample` 序列转换为标定引擎所需的 `TrackingSample`。
pub fn dram_samples_to_tracking(
    samples: &[DramWaveformSample],
    elapsed_s: f64,
) -> Vec<TrackingSample> {
    if samples.is_empty() {
        return Vec::new();
    }

    let mut valid_fgs: Vec<u16> = samples
        .iter()
        .map(|s| s.fg_period & 0x7FFF)
        .filter(|&fg| (100..20_000).contains(&fg))
        .collect();

    if valid_fgs.is_empty() {
        return Vec::new();
    }
    valid_fgs.sort_unstable();
    let fg_med = valid_fgs[valid_fgs.len() / 2];
    let rpm_fg = FG_RPM_NUMERATOR / (fg_med as f64);
    let ticks_fg = SYNC_TIMER_HZ * 60.0 / rpm_fg;

    // 利用窗口内连续 14-bit timer 锯齿波的回绕周期自校准每圈精确 ticks_per_rev，
    // 消除 FG_period 单 LSB (~300 ppm) 量化误差与主轴轻微漂移带来的相位偏置。
    let ticks_per_rev = refine_ticks_per_rev_from_wraps(samples, ticks_fg).unwrap_or(ticks_fg);
    let rpm_med = if ticks_per_rev > 1.0 {
        SYNC_TIMER_HZ * 60.0 / ticks_per_rev
    } else {
        rpm_fg
    };

    let denom = (samples.len().saturating_sub(1)).max(1) as f64;
    let mut out = Vec::with_capacity(samples.len());
    for (i, s) in samples.iter().enumerate() {
        let fg = s.fg_period & 0x7FFF;
        let rpm = if (100..20_000).contains(&fg) {
            FG_RPM_NUMERATOR / (fg as f64)
        } else {
            rpm_med
        };
        let angle_frac = if ticks_per_rev > 1.0 {
            ((s.timer14 as f64) / ticks_per_rev).rem_euclid(1.0)
        } else {
            -1.0
        };
        out.push(TrackingSample {
            timestamp_s: elapsed_s * (i as f64) / denom,
            psn: s.lpp_psn,
            rpm,
            angle_frac,
        });
    }
    out
}

/// 从连续 `timer14` 锯齿波的零点回绕边沿反推实测每圈精确 tick 数（`prev + step_med - curr`）。
fn refine_ticks_per_rev_from_wraps(samples: &[DramWaveformSample], ticks_fg: f64) -> Option<f64> {
    if samples.len() < 16 || ticks_fg <= 100.0 {
        return None;
    }
    let max_step = ticks_fg * 0.25;
    let mut steps = Vec::with_capacity(samples.len());
    for w in samples.windows(2) {
        let prev = w[0].timer14 as f64;
        let curr = w[1].timer14 as f64;
        let dt = curr - prev;
        if dt > 0.0 && dt < max_step {
            steps.push(dt);
        }
    }
    if steps.len() < 8 {
        return None;
    }
    steps.sort_by(|a, b| a.total_cmp(b));
    let step_med = steps[steps.len() / 2];

    let min_drop = ticks_fg * 0.5;
    let lo_bound = ticks_fg * 0.95;
    let hi_bound = ticks_fg * 1.05;
    let mut wraps = Vec::new();
    for w in samples.windows(2) {
        let prev = w[0].timer14 as f64;
        let curr = w[1].timer14 as f64;
        if prev - curr > min_drop {
            let est = prev + step_med - curr;
            if (lo_bound..=hi_bound).contains(&est) {
                wraps.push(est);
            }
        }
    }
    if wraps.len() < 3 {
        return None;
    }
    wraps.sort_by(|a, b| a.total_cmp(b));
    Some(wraps[wraps.len() / 2])
}

/// 包装 `Mt1809Drive`，以片上 DRAM 高速录波（`0xF1 0xE1` + `0xF1 0x06`）实现 `CalibrationHal`。
pub struct DramCalibrationSampler<'a, T: ScsiTransport> {
    drive: &'a mut Mt1809Drive<T>,
    sample_count: u16,
    dram_base: u32,
}

impl<'a, T: ScsiTransport> DramCalibrationSampler<'a, T> {
    /// 使用黄金安全区默认配置（`0x14_8000`、`1000` 点 = `16,000 B`）创建录波标定适配器。
    pub fn new(drive: &'a mut Mt1809Drive<T>) -> Self {
        Self {
            drive,
            sample_count: DRAM_CALIB_SAMPLE_COUNT,
            dram_base: DEFAULT_SAFE_DRAM_BASE,
        }
    }

    pub fn with_sample_count(mut self, count: u16) -> Self {
        self.sample_count = count.clamp(64, 1024);
        self
    }
}

impl<T: ScsiTransport> CalibrationHal for DramCalibrationSampler<'_, T> {
    fn media_id(&mut self) -> Result<String> {
        self.drive.read_dvdr_mid()
    }

    fn set_speed_kbps(&mut self, read_kbps: u16, write_kbps: u16) -> Result<()> {
        self.drive.set_speed_kbps(read_kbps, write_kbps)
    }

    fn seek_lba(&mut self, lba: u32) -> Result<()> {
        self.drive.seek_lba(lba)
    }

    fn sample_window(
        &mut self,
        lba: u32,
        settle_s: f64,
        window_s: f64,
    ) -> Result<Vec<TrackingSample>> {
        self.drive.seek_lba(lba)?;
        if settle_s > 0.0 {
            thread::sleep(Duration::from_secs_f64(settle_s));
        }

        // 若主轴/激光尚未聚焦导致 LPP 无效，自动唤醒主轴并重新寻道；若仍未锁住则立即 Fail-Fast 报错，避免空跑整盘
        let mut lpp_ok = self
            .drive
            .read_atomic_telemetry(false, false)
            .map(|p| (0x02_F000..=0x27_0000).contains(&p.lpp_psn))
            .unwrap_or(false);
        if !lpp_ok {
            let _ = self.drive.start_stop_unit(true, false);
            thread::sleep(Duration::from_millis(250));
            self.drive.seek_lba(lba)?;
            if settle_s > 0.0 {
                thread::sleep(Duration::from_secs_f64(settle_s));
            }
            lpp_ok = self
                .drive
                .read_atomic_telemetry(false, false)
                .map(|p| (0x02_F000..=0x27_0000).contains(&p.lpp_psn))
                .unwrap_or(false);
        }
        if !lpp_ok {
            return Err(litho_hal::HalError::Drive(format!(
                "LPP/focus not locked at LBA 0x{lba:06X}; please eject and reload the disc"
            )));
        }

        // 由 Layer 2 内置 AngleTimerGuard 自动完成 14-bit 定时器开启、预热同步、DRAM 录波与 RAII 恢复
        let delay_ticks = compute_delay_ticks(window_s, self.sample_count);
        let t0 = Instant::now();
        let raw_samples = self.drive.record_dram_waveform_with_angle_timer(
            self.dram_base,
            self.sample_count,
            0x00,
            delay_ticks,
            40,
        )?;
        let elapsed_s = (t0.elapsed().as_secs_f64() - 0.040).max(0.01);

        Ok(dram_samples_to_tracking(&raw_samples, elapsed_s))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn delay_ticks_scales_monotonically() {
        assert_eq!(compute_delay_ticks(0.08, 1000), 0);
        let d_600ms = compute_delay_ticks(0.60, 1000);
        let d_1000ms = compute_delay_ticks(1.00, 1000);
        assert!(d_600ms > 40 && d_600ms < 65, "d_600ms={d_600ms}");
        assert!(d_1000ms > d_600ms && d_1000ms < 110, "d_1000ms={d_1000ms}");
        assert_eq!(compute_delay_ticks(5.0, 1000), 255);
    }

    #[test]
    fn dram_samples_convert_to_tracking_accurately() {
        let fg: u16 = 3250; // ~2442.7 RPM
        let rpm = FG_RPM_NUMERATOR / (fg as f64);
        let ticks_per_rev = SYNC_TIMER_HZ * 60.0 / rpm;

        let mut samples = Vec::new();
        for i in 0..100 {
            let frac = (i as f64) * 0.02;
            let t14 = ((frac.rem_euclid(1.0) * ticks_per_rev).round() as u16) & 0x3FFF;
            samples.push(DramWaveformSample {
                lpp_psn: 0x05_0000 + (i / 10) * 16,
                timer14: t14,
                // 故意置位 bit15（0x51E1.bit7 硬件状态位），验证自动屏蔽为 15-bit 有效周期
                fg_period: fg | 0x8000,
                angle64_raw: 0,
                mmio_5503: 0x80,
                mmio_565a: 0,
                sbad_dc: 1500,
                rf_top: 0,
                rf_bottom: 0,
            });
        }
        let tracking = dram_samples_to_tracking(&samples, 0.10);
        assert_eq!(tracking.len(), 100);
        assert!((tracking[0].timestamp_s - 0.0).abs() < 1e-9);
        assert!((tracking[99].timestamp_s - 0.10).abs() < 1e-9);
        assert!((tracking[0].rpm - rpm).abs() < 1e-6);
        assert!((tracking[10].angle_frac - 0.20).abs() < 0.002);
    }

    #[test]
    fn timer14_wrap_self_calibration_recovers_exact_ticks_per_rev() {
        let true_ticks = 13_420.0f64;
        let step = 418.0f64;
        // 故意给一个偏大 1.5% 的 FG 初值，验证回绕自校准能精确拉回 true_ticks
        let biased_fg: u16 = 3400;
        let mut samples = Vec::new();
        for i in 0..250 {
            let t14 = (((i as f64) * step).rem_euclid(true_ticks).round() as u16) & 0x3FFF;
            samples.push(DramWaveformSample {
                lpp_psn: 0x08_0000 + (i / 10) * 16,
                timer14: t14,
                fg_period: biased_fg,
                angle64_raw: 0,
                mmio_5503: 0x80,
                mmio_565a: 0,
                sbad_dc: 1500,
                rf_top: 0,
                rf_bottom: 0,
            });
        }
        let ticks_fg = SYNC_TIMER_HZ * 60.0 / (FG_RPM_NUMERATOR / (biased_fg as f64));
        let refined = refine_ticks_per_rev_from_wraps(&samples, ticks_fg).unwrap();
        assert!(
            (refined - true_ticks).abs() < 1.5,
            "refined={refined}, expected={true_ticks}"
        );
    }
}
