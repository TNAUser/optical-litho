//! MediaTek MT1809（Pioneer DVR-220L / QSI DDW-243S）完整硬件驱动实现。

pub mod laser;
pub mod regs;
pub mod servo_dsp;
pub mod timer;

use std::thread;
use std::time::{Duration, Instant};

use litho_transport::{
    DebugCdbProfile, DebugMemoryBus, Mt1809Protocol, OpticalFeedback, OpticalScanSample,
    ScsiTransport,
};
#[cfg(windows)]
use litho_transport::SptiTransport;

use crate::mmc::{self, DriveInfo, InquiryInfo};
use crate::mt1809::laser::{
    ClvWriteSpeed, DiscStrategyDescriptor, LaserControlPolicy, LiveWritePsn, WsgPulseSnapshot,
};
use crate::mt1809::servo_dsp::{RfEnvelope, RfEnvelopeMode};
use crate::mt1809::timer::{AngleTimerGuard, SampleMode};
use crate::{CalibrationHal, LaserModulationHal, OpticalScanHal, Result, TrackingSample};

/// 单次 `sample_window` 的最大采样点数安全保护上限（防止离线极速 Mock 无限分配内存）。
pub const DEFAULT_MAX_WINDOW_SAMPLES: usize = 65_536;

/// MT1809 光驱驱动主体：组合 `Mt1809Protocol<T>`，实现芯片无关 HAL Trait 与 MT1809 高级硬件能力。
pub struct Mt1809Drive<T: ScsiTransport> {
    proto: Mt1809Protocol<T>,
    epoch: Instant,
    sample_mode: SampleMode,
    wake_delay: Duration,
    max_window_samples: usize,
    laser_policy: LaserControlPolicy,
    rf_mode: RfEnvelopeMode,
}

#[cfg(windows)]
impl Mt1809Drive<SptiTransport> {
    /// 在 Windows 上直接打开物理光驱盘符（例如 `"F"` 或 `"F:"`）。
    pub fn open_spti(drive: &str) -> Result<Self> {
        let transport = SptiTransport::open(drive)?;
        Ok(Self::new(transport))
    }
}

impl<T: ScsiTransport> Mt1809Drive<T> {
    /// 基于任意 `ScsiTransport`（SPTI / SG_IO / Mock）构造标准 MT1809 驱动。
    pub fn new(transport: T) -> Self {
        Self {
            proto: Mt1809Protocol::new(transport),
            epoch: Instant::now(),
            sample_mode: SampleMode::BlankFast3Byte,
            wake_delay: Duration::from_millis(60),
            max_window_samples: DEFAULT_MAX_WINDOW_SAMPLES,
            laser_policy: LaserControlPolicy::default(),
            rf_mode: RfEnvelopeMode::DvdMinusR,
        }
    }

    /// 使用自定义 `DebugCdbProfile` 构造驱动（适配同系不同 Vendor CDB 映射的固件）。
    pub fn with_cdb_profile(transport: T, profile: DebugCdbProfile) -> Self {
        Self {
            proto: Mt1809Protocol::with_profile(transport, profile),
            epoch: Instant::now(),
            sample_mode: SampleMode::BlankFast3Byte,
            wake_delay: Duration::from_millis(60),
            max_window_samples: DEFAULT_MAX_WINDOW_SAMPLES,
            laser_policy: LaserControlPolicy::default(),
            rf_mode: RfEnvelopeMode::DvdMinusR,
        }
    }

    pub fn protocol(&self) -> &Mt1809Protocol<T> {
        &self.proto
    }

    pub fn protocol_mut(&mut self) -> &mut Mt1809Protocol<T> {
        &mut self.proto
    }

    pub fn into_inner(self) -> T {
        self.proto.into_inner()
    }

    /// 切换采样模式（默认 `SampleMode::BlankFast3Byte`，已刻盘回读可切至 `SampleMode::Full24BitLpp`）。
    pub fn set_sample_mode(&mut self, mode: SampleMode) {
        self.sample_mode = mode;
    }

    pub fn sample_mode(&self) -> SampleMode {
        self.sample_mode
    }

    /// 设置主轴自动唤醒轮询间隔（默认 60 ms；单元测试中可设为 `Duration::ZERO` 加速）。
    pub fn set_wake_delay(&mut self, delay: Duration) {
        self.wake_delay = delay;
    }

    /// 设置单次 `sample_window` 的最大采样点数上限。
    pub fn set_max_window_samples(&mut self, max_samples: usize) {
        self.max_window_samples = max_samples.max(1);
    }

    /// 设置硬件 RF 包络引擎介质模式（默认 `RfEnvelopeMode::DvdMinusR`）。
    pub fn set_rf_envelope_mode(&mut self, mode: RfEnvelopeMode) {
        self.rf_mode = mode;
    }

    /// 获取当前激光控制安全开关策略。
    pub fn laser_policy(&self) -> LaserControlPolicy {
        self.laser_policy
    }

    /// 显式开启在线激光功率/策略写入权限（默认关闭以防误操作）。
    pub fn enable_live_write_modulation(&mut self, max_dac: u16) {
        self.laser_policy = LaserControlPolicy {
            allow_live_write_modulation: true,
            max_dac: max_dac.min(regs::MAX_WRITE_POWER_DAC),
        };
    }

    /// 显式关闭在线激光功率/策略写入权限。
    pub fn disable_live_write_modulation(&mut self) {
        self.laser_policy.allow_live_write_modulation = false;
    }

    // --- 底层调试总线直读/写 ---

    pub fn read_mem8(&mut self, addr: u16) -> Result<u8> {
        Ok(self.proto.read_mem8(addr)?)
    }

    pub fn write_mem8(&mut self, addr: u16, val: u8) -> Result<()> {
        Ok(self.proto.write_mem8(addr, val)?)
    }

    // --- 标准 MMC 命令 ---

    pub fn test_unit_ready(&mut self) -> bool {
        mmc::test_unit_ready(self.proto.transport_mut())
    }

    pub fn inquiry(&mut self) -> Result<InquiryInfo> {
        mmc::inquiry(self.proto.transport_mut())
    }

    pub fn get_current_profile(&mut self) -> Result<u16> {
        mmc::get_current_profile(self.proto.transport_mut())
    }

    pub fn read_disc_status(&mut self) -> Result<u8> {
        mmc::read_disc_status(self.proto.transport_mut())
    }

    pub fn read_dvdr_mid(&mut self) -> Result<String> {
        mmc::read_dvdr_mid(self.proto.transport_mut())
    }

    pub fn start_stop_unit(&mut self, start: bool, load_eject: bool) -> Result<()> {
        mmc::start_stop_unit(self.proto.transport_mut(), start, load_eject)
    }

    pub fn get_drive_info(&mut self) -> Result<DriveInfo> {
        mmc::get_drive_info(self.proto.transport_mut())
    }

    // --- 14-bit 硬件角度定时器与实时遥测 ---

    /// 获取 14-bit 硬件角度定时器 RAII 守护（离开作用域自动恢复所有寄存器）。
    pub fn acquire_angle_timer(&mut self) -> Result<AngleTimerGuard<'_, Mt1809Protocol<T>>> {
        AngleTimerGuard::acquire(&mut self.proto)
    }

    pub fn read_fg_period(&mut self) -> Result<u16> {
        timer::read_fg_period(&mut self.proto)
    }

    pub fn read_rpm(&mut self) -> Result<f64> {
        Ok(timer::fg_period_to_rpm(self.read_fg_period()?))
    }

    pub fn read_lpp_psn_safe(&mut self) -> Result<(f64, u32)> {
        timer::read_lpp_psn_safe(&mut self.proto, self.epoch, 5)
    }

    pub fn read_sync_timer14(&mut self) -> Result<u16> {
        timer::read_sync_timer14(&mut self.proto)
    }

    // --- Servo DSP 桥接 & RF/Beta 引擎 ---

    pub fn read_servo_dsp(&mut self, reg: u8) -> Result<u16> {
        servo_dsp::read_servo_dsp(&mut self.proto, reg)
    }

    pub fn read_servo_dsp_ext(&mut self, reg_lo: u8) -> Result<u16> {
        servo_dsp::read_servo_dsp_ext(&mut self.proto, reg_lo)
    }

    pub fn write_servo_dsp(&mut self, reg: u8, val: u16) -> Result<()> {
        servo_dsp::write_servo_dsp(&mut self.proto, reg, val)
    }

    pub fn is_focus_locked(&mut self) -> Result<bool> {
        servo_dsp::is_focus_locked(&mut self.proto)
    }

    pub fn read_rf_envelope_with_mode(&mut self, mode: RfEnvelopeMode) -> Result<RfEnvelope> {
        servo_dsp::read_rf_envelope(&mut self.proto, mode)
    }

    // --- Vendor 0xF3 0x0C / 0x0E 质量扫描与批量 Dump 透传 ---

    pub fn enable_quality_scan(&mut self) -> Result<()> {
        Ok(self.proto.f3_0c_enable_scan()?)
    }

    pub fn disable_quality_scan(&mut self) -> Result<()> {
        Ok(self.proto.f3_0c_disable_scan()?)
    }

    pub fn scan_seek_psn(&mut self, psn: u32, scan_mode: bool) -> Result<()> {
        Ok(self.proto.f3_0c_seek_psn(psn, scan_mode)?)
    }

    pub fn read_optical_feedback(&mut self) -> Result<OpticalFeedback> {
        Ok(self.proto.f3_0c_read_optical_feedback()?)
    }

    pub fn read_optical_scan_frame(&mut self, use_subcmd_80: bool) -> Result<OpticalScanSample> {
        Ok(self.proto.f3_0e_optical_scan(use_subcmd_80)?)
    }

    pub fn dump_mmio_4000(&mut self) -> Result<Vec<u8>> {
        Ok(self.proto.f3_0e_dump_mmio_4000()?)
    }

    pub fn dump_servo_dsp_page(&mut self) -> Result<Vec<u8>> {
        Ok(self.proto.f3_0e_dump_servo_dsp_page()?)
    }

    // --- 策略与 WSG 只读/控制 ---

    pub fn read_disc_descriptor(&mut self) -> Result<DiscStrategyDescriptor> {
        laser::read_disc_descriptor(&mut self.proto)
    }

    pub fn read_wsg_pulse_snapshot(&mut self) -> Result<WsgPulseSnapshot> {
        laser::read_wsg_pulse_snapshot(&mut self.proto)
    }

    pub fn force_clv_speed(&mut self, speed: ClvWriteSpeed) -> Result<()> {
        laser::force_clv_speed(&mut self.proto, self.laser_policy, speed)
    }

    pub fn latch_wsg_strobe(&mut self) -> Result<()> {
        laser::latch_wsg_strobe(&mut self.proto, self.laser_policy)
    }
}

impl<T: ScsiTransport> CalibrationHal for Mt1809Drive<T> {
    fn media_id(&mut self) -> Result<String> {
        self.read_dvdr_mid()
    }

    fn set_speed_kbps(&mut self, read_kbps: u16, write_kbps: u16) -> Result<()> {
        mmc::set_speed_kbps(self.proto.transport_mut(), read_kbps, write_kbps)
    }

    fn seek_lba(&mut self, lba: u32) -> Result<()> {
        mmc::seek_lba(self.proto.transport_mut(), lba)
    }

    fn sample_window(
        &mut self,
        lba: u32,
        settle_s: f64,
        window_s: f64,
    ) -> Result<Vec<TrackingSample>> {
        self.seek_lba(lba)?;
        if settle_s > 0.0 {
            thread::sleep(Duration::from_secs_f64(settle_s));
        }

        // LPP 为 0 或主轴停转时自动发送 START STOP UNIT 唤醒主轴并重新寻道
        let epoch = self.epoch;
        let wake_delay = self.wake_delay;
        let (fg0, psn0) = {
            // 拆分借用：先按需检查 FG/LPP，若无效则经 transport 唤醒
            let mut woke = false;
            let mut locked = None;
            for attempt in 0..12 {
                let fg = timer::read_fg_period(&mut self.proto)?;
                let (_, psn) = timer::read_lpp_psn_safe(&mut self.proto, epoch, 5)?;
                if timer::is_valid_fg(fg) && timer::is_valid_lpp_psn(psn) {
                    locked = Some((fg, psn));
                    break;
                }
                if !woke && (psn == 0 || !timer::is_valid_fg(fg)) {
                    woke = true;
                    let _ = mmc::start_stop_unit(self.proto.transport_mut(), true, false);
                    if !wake_delay.is_zero() {
                        thread::sleep(wake_delay);
                    }
                    mmc::seek_lba(self.proto.transport_mut(), lba)?;
                } else if attempt < 11 && !wake_delay.is_zero() {
                    thread::sleep(wake_delay);
                }
            }
            match locked {
                Some(pair) => pair,
                None => {
                    let fg = timer::read_fg_period(&mut self.proto)?;
                    let (_, psn) = timer::read_lpp_psn_safe(&mut self.proto, epoch, 5)?;
                    if timer::is_valid_fg(fg) && timer::is_valid_lpp_psn(psn) {
                        (fg, psn)
                    } else {
                        return Err(crate::HalError::Drive(format!(
                            "spindle/LPP not locked at LBA 0x{lba:06X} (fg=0x{fg:04X}, psn=0x{psn:06X})"
                        )));
                    }
                }
            }
        };

        let window = Duration::from_secs_f64(window_s.max(0.0));
        let mode = self.sample_mode;
        let max_samples = self.max_window_samples;

        // RAII 自动开启 14-bit 定时器并在退出（含错误路径）时无条件恢复原寄存器
        // 空白盘与已刻盘逐扇区模式均统一使用 3 字节极速轮询 + 529.2 kHz 精确时间戳对齐 + fg0/fg1 首尾平均
        let mut guard = AngleTimerGuard::acquire(&mut self.proto)?;
        let samples = match mode {
            SampleMode::BlankFast3Byte | SampleMode::Full24BitLpp => {
                timer::sample_window_fast_3byte(guard.bus(), epoch, fg0, psn0, window, max_samples)?
            }
        };
        guard.release()?;
        Ok(samples)
    }
}

impl<T: ScsiTransport> OpticalScanHal for Mt1809Drive<T> {
    fn read_rf_envelope(&mut self) -> Result<RfEnvelope> {
        servo_dsp::read_rf_envelope(&mut self.proto, self.rf_mode)
    }

    fn read_sbad_dc(&mut self) -> Result<u16> {
        servo_dsp::read_sbad_dc(&mut self.proto)
    }
}

impl<T: ScsiTransport> LaserModulationHal for Mt1809Drive<T> {
    fn disable_ropc(&mut self) -> Result<()> {
        laser::disable_ropc(&mut self.proto, self.laser_policy)
    }

    fn set_write_power_atomic(
        &mut self,
        bias: u16,
        peak: u16,
        wait_ack: bool,
    ) -> Result<(u16, u16)> {
        laser::set_write_power_atomic(&mut self.proto, self.laser_policy, bias, peak, wait_ack)
    }

    fn read_live_write_psn(&mut self) -> Result<LiveWritePsn> {
        laser::read_live_write_psn(&mut self.proto)
    }

    fn force_4x_clv(&mut self) -> Result<()> {
        laser::force_4x_clv(&mut self.proto, self.laser_policy)
    }

    fn override_disc_idx(&mut self, idx: u8) -> Result<()> {
        laser::override_disc_idx(&mut self.proto, self.laser_policy, idx)
    }
}
