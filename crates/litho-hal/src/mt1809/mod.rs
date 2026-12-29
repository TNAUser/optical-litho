//! MediaTek MT1809（Pioneer DVR-220L / QSI DDW-243S）完整硬件驱动实现。

pub mod laser;
pub mod regs;
pub mod servo_dsp;
pub mod timer;

use std::thread;
use std::time::{Duration, Instant};

use litho_transport::{
    AtomicTelemetryPacket, DRAM_WAVEFORM_RECORD_LEN, DebugCdbProfile, DebugMemoryBus,
    DramWaveformSample, LABELFLASH_MAX_WRITE_SECTORS, LABELFLASH_SECTOR_BYTES,
    LabelFlashModePage2D, LutConfigAck, Mt1809Protocol, OpticalFeedback, OpticalScanSample,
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
use crate::{
    CalibrationHal, DVD_RAW_PSN_SAFE_MIN, HalError, LaserModulationHal, OpticalScanHal,
    RawPsnAccessHal, Result, TrackingSample,
};

/// 单次 `sample_window` 的最大采样点数安全保护上限（防止离线极速 Mock 无限分配内存）。
pub const DEFAULT_MAX_WINDOW_SAMPLES: usize = 65_536;

/// Milestone 2 定制固件 `set_laser_power (B07:0xFB00)` 写激光功率门控模式。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PowerGateMode {
    /// 原厂透传（默认）。
    Stock,
    /// 相对比例缩放：`P_out = P_auto * (scale_k / 128)`（`128 = 100%`，保留原厂内外圈速度/ROPC 均匀性）。
    RelativeScale(u8),
    /// 绝对 15-bit DAC 锁定（`DSP 0xCA / 0xCC`），用于实验室单环绝对标定。
    AbsoluteLock { bias_dac: u16, peak_dac: u16 },
}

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

    // --- 外部 DRAM DMA（0xF1 0x05 / 0x06）---

    /// `Vendor 0xF1 0x05`：批量写入外部 DRAM（24-bit 地址，`1..=65535` 字节）。
    pub fn write_dram(&mut self, dram_addr: u32, data: &[u8]) -> Result<()> {
        Ok(self.proto.f1_05_write_dram(dram_addr, data)?)
    }

    /// `Vendor 0xF1 0x06`：批量读取外部 DRAM（24-bit 地址，`1..=65535` 字节）。
    pub fn read_dram(&mut self, dram_addr: u32, len: u16) -> Result<Vec<u8>> {
        Ok(self.proto.f1_06_read_dram(dram_addr, len)?)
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

    // --- Milestone 1 / 2 定制固件高速遥测、DRAM 录波与硬件级门控 ---

    /// 零副作用探测光驱是否已刷入本项目的魔改固件（基于只读 `0xF1 0xE0 flags=0x00` 与 `0xA5` 尾魔数）。
    pub fn has_custom_firmware(&mut self) -> bool {
        self.proto.has_custom_firmware()
    }

    /// `0xF1 0xE0`：关中断原子遥测打包读（20 B，零时间撕裂）。
    pub fn read_atomic_telemetry(
        &mut self,
        include_sbad: bool,
        include_rf: bool,
    ) -> Result<AtomicTelemetryPacket> {
        let flags = u8::from(include_sbad) | (u8::from(include_rf) << 1);
        Ok(self.proto.f1_e0_atomic_telemetry(flags)?)
    }

    /// `0xF1 0xE2 mode=0x00`：批量高速读取 `2..=255` 字节连续 XDATA/MMIO。
    pub fn bulk_read_mem(&mut self, start_addr: u16, count: u8) -> Result<Vec<u8>> {
        Ok(self.proto.f1_e2_bulk_read_mem(start_addr, count)?)
    }

    /// `0xF1 0xE2 mode=0x01`：批量高速读取 `1..=127` 个 16-bit Servo DSP 寄存器。
    pub fn bulk_read_dsp(&mut self, start_reg: u8, count: u8) -> Result<Vec<u16>> {
        Ok(self.proto.f1_e2_bulk_read_dsp(start_reg, count)?)
    }

    /// 校验默认安全录波的黄金安全区边界（`[0x14_8000, 0x14_C000]`）与 Fail-Loud 2D LUT 重叠互斥。
    fn validate_dram_waveform_safe(&mut self, dram_addr: u32, count: u16) -> Result<()> {
        let total_bytes = (count as usize) * DRAM_WAVEFORM_RECORD_LEN;
        if count == 0 || total_bytes > u16::MAX as usize {
            return Err(HalError::Drive(format!(
                "invalid DRAM waveform count {count} (must be 1..=4095)"
            )));
        }
        let end_addr = dram_addr.checked_add(total_bytes as u32).ok_or_else(|| {
            HalError::Drive(format!(
                "DRAM waveform address overflow: 0x{dram_addr:06X} + {total_bytes}"
            ))
        })?;
        if dram_addr < regs::DRAM_GOLD_SAFE_START || end_addr > regs::DRAM_GOLD_SAFE_END {
            return Err(HalError::Drive(format!(
                "DRAM waveform range [0x{dram_addr:06X}, 0x{end_addr:06X}) is outside gold safe window [0x{:06X}, 0x{:06X}); use record_dram_waveform_unchecked() for explicit probing",
                regs::DRAM_GOLD_SAFE_START,
                regs::DRAM_GOLD_SAFE_END,
            )));
        }

        // Fail-Loud 重叠互斥检查：当 M2_FLAGS.bit3 == 1 时禁止录波覆盖当前激活的 2D LUT 区间。
        let ctrl = self.proto.f1_e2_bulk_read_mem(regs::XDATA_M2_FLAGS, 12)?;
        let m2_flags = ctrl[0];
        if (m2_flags & regs::M2_FLAG_2D_LUT_ENABLE) != 0 {
            let lut_base = ((ctrl[6] as u32) << 16) | ((ctrl[7] as u32) << 8) | (ctrl[8] as u32);
            let lut_rows_raw = ctrl[11];
            let lut_rows: u32 = if lut_rows_raw == 0 {
                256
            } else {
                lut_rows_raw as u32
            };
            let lut_len = lut_rows * (regs::POWER_LUT_ANGLES_PER_ROW as u32);
            let lut_end = lut_base.saturating_add(lut_len);
            if dram_addr < lut_end && lut_base < end_addr {
                return Err(HalError::Drive(format!(
                    "FAIL-LOUD: DRAM waveform range [0x{dram_addr:06X}, 0x{end_addr:06X}) overlaps active 2D power LUT [0x{lut_base:06X}, 0x{lut_end:06X}) while M2_FLAGS.bit3=1 (0x{m2_flags:02X}); disable 2D LUT first or use a disjoint DRAM region"
                )));
            }
        }
        Ok(())
    }

    /// `0xF1 0xE1` + `0xF1 0x06`：8051 高速 DRAM 录波并一次性 DMA 回读解析为 `Vec<DramWaveformSample>`（默认安全入口）。
    ///
    /// **安全护栏（默认严防）**：
    /// 1. **黄金安全区硬约束**：强制要求 `[dram_addr, dram_addr + count * 16)` 严格落在
    ///    `regs::DRAM_GOLD_SAFE_START..=regs::DRAM_GOLD_SAFE_END`（`0x14_8000..=0x14_C000`，共 16 KB = 最多 1024 条样本），
    ///    死守上下 4 KB 保护带（避开 `0x000000..0x13FFFF` Ring Buffer 冲刷、`0x143000..0x146FFF` 冷路径系统表与 `0x14D000+` 日志区）；
    /// 2. **Fail-Loud 2D LUT 重叠互斥检查**：读取 `XDATA[0x8A65..0x8A70]`，若 `M2_FLAGS.bit3 == 1`（2D 功率查表激活）
    ///    且录波区间与当前激活 LUT 区间 `[lut_base, lut_base + lut_rows * 64)` 发生重叠，立即返回 `Err` 拒绝覆写。
    ///
    /// 若需同时自动开关并 RAII 恢复 14-bit 硬件角度定时器，请优先使用
    /// [`Self::record_dram_waveform_with_angle_timer`]；
    /// 若需执行高级调试或定制内存布局探测，请显式调用 [`Self::record_dram_waveform_unchecked`]。
    pub fn record_dram_waveform(
        &mut self,
        dram_addr: u32,
        count: u16,
        flags: u8,
        delay_ticks: u8,
    ) -> Result<Vec<DramWaveformSample>> {
        self.validate_dram_waveform_safe(dram_addr, count)?;
        self.record_dram_waveform_unchecked(dram_addr, count, flags, delay_ticks)
    }

    /// 内置 `AngleTimerGuard` RAII 保护的 DRAM 高速录波组合入口。
    ///
    /// 流程：
    /// 1. 执行与 [`Self::record_dram_waveform`] 完全一致的黄金安全区边界校验与 Fail-Loud 2D LUT 重叠互斥检查；
    /// 2. 自动获取 [`AngleTimerGuard`]（备份并开启 `529.2 kHz` 14-bit 硬件角度定时器）；
    /// 3. 若 `warmup_ms > 0`，等待首个主轴零点同步脉冲到来；
    /// 4. 执行 `0xF1 0xE1` + `0xF1 0x06` 高速录波并解析为 `Vec<DramWaveformSample>`；
    /// 5. 无论成功或出错，由 [`AngleTimerGuard`] 严格恢复 `REG_SYNC_MODE = 0x00`、`REG_SYNC_MUX = orig & 0x9F`、`REG_SYNC_CNT_HI/LO`。
    pub fn record_dram_waveform_with_angle_timer(
        &mut self,
        dram_addr: u32,
        count: u16,
        flags: u8,
        delay_ticks: u8,
        warmup_ms: u64,
    ) -> Result<Vec<DramWaveformSample>> {
        self.validate_dram_waveform_safe(dram_addr, count)?;
        let mut guard = AngleTimerGuard::acquire(&mut self.proto)?;
        if warmup_ms > 0 {
            std::thread::sleep(Duration::from_millis(warmup_ms));
        }
        let total_bytes = (count as usize) * DRAM_WAVEFORM_RECORD_LEN;
        let _summary = guard
            .bus()
            .f1_e1_dram_record(flags, dram_addr, count, delay_ticks)?;
        let raw = guard
            .bus()
            .f1_06_read_dram(dram_addr, total_bytes as u16)?;
        let samples = raw
            .chunks_exact(DRAM_WAVEFORM_RECORD_LEN)
            .map(|c| DramWaveformSample::parse(c).map_err(HalError::from))
            .collect::<Result<Vec<_>>>()?;
        guard.release()?;
        Ok(samples)
    }

    /// `0xF1 0xE1` + `0xF1 0x06`：显式绕过黄金安全区边界与 2D LUT 互斥检查的原始 DRAM 录波入口。
    ///
    /// 仅校验 `count` 基本范围（`1..=4095`，即 `count * 16 <= 65535` 字节），供高级调试与定制 DRAM 布局探测使用。
    pub fn record_dram_waveform_unchecked(
        &mut self,
        dram_addr: u32,
        count: u16,
        flags: u8,
        delay_ticks: u8,
    ) -> Result<Vec<DramWaveformSample>> {
        let total_bytes = (count as usize) * DRAM_WAVEFORM_RECORD_LEN;
        if count == 0 || total_bytes > u16::MAX as usize {
            return Err(HalError::Drive(format!(
                "invalid DRAM waveform count {count} (must be 1..=4095)"
            )));
        }
        let _summary = self
            .proto
            .f1_e1_dram_record(flags, dram_addr, count, delay_ticks)?;
        let raw = self.proto.f1_06_read_dram(dram_addr, total_bytes as u16)?;
        raw.chunks_exact(DRAM_WAVEFORM_RECORD_LEN)
            .map(|c| DramWaveformSample::parse(c).map_err(HalError::from))
            .collect()
    }

    /// 写入控制块首尾 Guard Canary 哨兵（`0x8A60 = 0x5A`, `0x8A73 = 0xA5`）。
    pub fn arm_control_block_canaries(&mut self) -> Result<()> {
        self.proto
            .write_mem8(regs::XDATA_GUARD_HEAD, regs::CANARY_HEAD_VAL)?;
        self.proto
            .write_mem8(regs::XDATA_GUARD_TAIL, regs::CANARY_TAIL_VAL)?;
        Ok(())
    }

    /// Fail-Loud 校验控制块首尾 Guard Canary 及 `WD_REASON != 0xE0`；若发现被原厂篡改立即返回 `Err`。
    pub fn check_control_block_canary(&mut self) -> Result<()> {
        let block = self.proto.f1_e2_bulk_read_mem(regs::XDATA_GUARD_HEAD, 20)?;
        let head = block[0];
        let wd_reason = block[3];
        let tail = block[19];
        if head != regs::CANARY_HEAD_VAL
            || tail != regs::CANARY_TAIL_VAL
            || wd_reason == regs::WD_REASON_CANARY_CORRUPT
        {
            return Err(HalError::Drive(format!(
                "FAIL-LOUD: M2 control block canary corrupted! head=0x{head:02X} (expect 0x{:02X}), tail=0x{tail:02X} (expect 0x{:02X}), wd_reason=0x{wd_reason:02X}",
                regs::CANARY_HEAD_VAL,
                regs::CANARY_TAIL_VAL,
            )));
        }
        Ok(())
    }

    /// 配置 Milestone 2 写激光功率门控模式（受 `laser_policy` 安全开关保护）。
    pub fn set_power_gate_mode(&mut self, mode: PowerGateMode) -> Result<()> {
        if !matches!(mode, PowerGateMode::Stock) && !self.laser_policy.allow_live_write_modulation {
            return Err(HalError::Drive(
                "live write modulation is disabled; call enable_live_write_modulation() first"
                    .into(),
            ));
        }
        let cur = self.proto.read_mem8(regs::XDATA_M2_FLAGS)?;
        let cleared = cur & !regs::M2_FLAG_PWR_MODE_MASK;
        match mode {
            PowerGateMode::Stock => {
                self.proto.write_mem8(regs::XDATA_M2_FLAGS, cleared)?;
            }
            PowerGateMode::RelativeScale(scale_k) => {
                self.arm_control_block_canaries()?;
                self.proto.write_mem8(regs::XDATA_PWR_SCALE_K, scale_k)?;
                self.proto
                    .write_mem8(regs::XDATA_M2_FLAGS, cleared | regs::M2_FLAG_PWR_SCALE)?;
            }
            PowerGateMode::AbsoluteLock { bias_dac, peak_dac } => {
                let b = bias_dac.min(self.laser_policy.max_dac);
                let p = peak_dac.min(self.laser_policy.max_dac);
                self.arm_control_block_canaries()?;
                self.proto.write_mem16_be(regs::XDATA_MAN_BIAS_HI, b)?;
                self.proto.write_mem16_be(regs::XDATA_MAN_PEAK_HI, p)?;
                self.proto
                    .write_mem8(regs::XDATA_M2_FLAGS, cleared | regs::M2_FLAG_PWR_ABSOLUTE)?;
            }
        }
        Ok(())
    }

    /// 开关 Milestone 2 流式写盘期 `0xF1` 只读遥测穿透（置 `true` 后在写盘中可放行 `0xF1 0xE0/0x02`）。
    pub fn set_write_f1_passthrough(&mut self, enable: bool) -> Result<()> {
        let cur = self.proto.read_mem8(regs::XDATA_M2_FLAGS)?;
        let next = if enable {
            self.arm_control_block_canaries()?;
            cur | regs::M2_FLAG_WRITE_F1_PASSTHROUGH
        } else {
            cur & !regs::M2_FLAG_WRITE_F1_PASSTHROUGH
        };
        Ok(self.proto.write_mem8(regs::XDATA_M2_FLAGS, next)?)
    }

    /// 灌入 2D 动态功率查找表（每行 64 B 对应 64 步硬件角度，每格 1 B 比例系数 `K`，`128=100%`）并通过 `0xF1 0xE4` 激活。
    pub fn configure_2d_power_lut(
        &mut self,
        dram_addr: u32,
        start_psn: u32,
        lut_bytes: &[u8],
    ) -> Result<LutConfigAck> {
        if !self.laser_policy.allow_live_write_modulation {
            return Err(HalError::Drive(
                "live write modulation is disabled; call enable_live_write_modulation() first"
                    .into(),
            ));
        }
        if lut_bytes.is_empty()
            || !lut_bytes
                .len()
                .is_multiple_of(regs::POWER_LUT_ANGLES_PER_ROW)
        {
            return Err(HalError::Drive(format!(
                "2D power LUT length {} must be a non-zero multiple of {} bytes",
                lut_bytes.len(),
                regs::POWER_LUT_ANGLES_PER_ROW
            )));
        }
        let rows = lut_bytes.len() / regs::POWER_LUT_ANGLES_PER_ROW;
        if rows > 256 {
            return Err(HalError::Drive(format!(
                "2D power LUT row count {rows} exceeds maximum 256 ECC blocks"
            )));
        }
        let rows_u8 = if rows == 256 { 0 } else { rows as u8 };
        self.proto.f1_05_write_dram(dram_addr, lut_bytes)?;
        let psn_hi16 = ((start_psn >> 8) & 0xFFFF) as u16;
        Ok(self
            .proto
            .f1_e4_configure_power_lut(true, dram_addr, psn_hi16, rows_u8)?)
    }

    /// 关闭 2D 动态功率查找表直驱（清零 `M2_FLAGS.bit3`）。
    pub fn disable_2d_power_lut(&mut self) -> Result<LutConfigAck> {
        Ok(self.proto.f1_e4_configure_power_lut(false, 0, 0, 0)?)
    }

    /// 开关 Milestone 2 Phase B 预刻槽 Raw Bitstream 3 点补丁，并设置 `MMIO[0x45A8]` 自定义像素分频。
    pub fn set_raw_bitstream_override(&mut self, enable: bool, div0: u8, div1: u8) -> Result<()> {
        if enable && !self.laser_policy.allow_live_write_modulation {
            return Err(HalError::Drive(
                "live write modulation is disabled; call enable_live_write_modulation() first"
                    .into(),
            ));
        }
        if enable {
            self.proto.write_mem8(regs::XDATA_RAW_DIV_0, div0)?;
            self.proto.write_mem8(regs::XDATA_RAW_DIV_1, div1)?;
        }
        let cur = self.proto.read_mem8(regs::XDATA_M2_FLAGS)?;
        let next = if enable {
            self.arm_control_block_canaries()?;
            cur | regs::M2_FLAG_RAW_BITSTREAM_ENABLE
        } else {
            cur & !regs::M2_FLAG_RAW_BITSTREAM_ENABLE
        };
        Ok(self.proto.write_mem8(regs::XDATA_M2_FLAGS, next)?)
    }

    /// 底层开关 LabelFlash 通道（`MODE SELECT(10)` Page `0x2D`：`B00:0x65C4`，置位 `bit 0x25.0` / `XDATA[0x818B]`）。
    pub fn set_labelflash_mode(&mut self, enable: bool) -> Result<()> {
        if enable && !self.laser_policy.allow_live_write_modulation {
            return Err(HalError::Drive(
                "live write modulation is disabled; call enable_live_write_modulation() first"
                    .into(),
            ));
        }
        Ok(self.proto.mode_select_labelflash(enable)?)
    }

    /// 一键进入 Phase B 预刻槽 Raw Bitstream 直通模式（绕过硬件 ECC / EFMPlus，`MMIO[0x4500]=0x4C`）：
    /// 1. 武装 `M2_FLAGS.bit4`、Guard Canary (`0x5A/0xA5`) 与 `MMIO[0x45A8]` 分频 `div0/div1`；
    /// 2. 发送 `MODE SELECT(10) Page 0x2D` 激活 LabelFlash 通道。
    ///
    /// 调用前请先 `seek_lba` 锁定目标预刻槽半径；退出时务必调用 [`Self::exit_raw_bitstream_mode`]。
    pub fn enter_raw_bitstream_mode(&mut self, div0: u8, div1: u8) -> Result<()> {
        self.set_raw_bitstream_override(true, div0, div1)?;
        self.set_labelflash_mode(true)
    }

    /// 在 Phase B Raw Bitstream 模式下向光盘写入原始通道比特流（无需 `"tG"`，自动走 `B12:0x58A2 -> 0x4500=0x4C`）。
    pub fn write_raw_bitstream(&mut self, lba: u32, raw_bits: &[u8]) -> Result<()> {
        if !self.laser_policy.allow_live_write_modulation {
            return Err(HalError::Drive(
                "live write modulation is disabled; call enable_live_write_modulation() first"
                    .into(),
            ));
        }
        Ok(self.proto.labelflash_write12(lba, raw_bits)?)
    }

    /// 安全退出 Phase B Raw Bitstream 直通模式（关闭 Page `0x2D` LabelFlash 并清零 `M2_FLAGS.bit4`）。
    pub fn exit_raw_bitstream_mode(&mut self) -> Result<()> {
        let r1 = self.proto.mode_select_labelflash(false);
        let r2 = self.set_raw_bitstream_override(false, 0, 0);
        r1?;
        r2
    }

    /// 开关 Milestone 2 v2.5 欠功率重试 / 写中停光重同步禁用位（`M2_FLAGS.bit5 = 0x20`，受 Canary 保护）。
    ///
    /// 启用后可让 `K=56 (43.8%)` 等极低功率模拟灰度档位保持全程满速，不触发 `XDATA[0x80C4].bit6` 写中停光降速；
    /// 真实硬件错误（Buffer Underrun / 脱焦 / 主轴异常 / TF2 看门狗）仍受保护。
    pub fn set_low_power_retry_disabled(&mut self, disable: bool) -> Result<()> {
        if disable && !self.laser_policy.allow_live_write_modulation {
            return Err(HalError::Drive(
                "live write modulation is disabled; call enable_live_write_modulation() first"
                    .into(),
            ));
        }
        let cur = self.proto.read_mem8(regs::XDATA_M2_FLAGS)?;
        let next = if disable {
            self.arm_control_block_canaries()?;
            cur | regs::M2_FLAG_NO_LOW_PWR_RETRY
        } else {
            cur & !regs::M2_FLAG_NO_LOW_PWR_RETRY
        };
        Ok(self.proto.write_mem8(regs::XDATA_M2_FLAGS, next)?)
    }

    /// 开关 Milestone 2 v2.5 LabelFlash WCK DVD 通道时钟对齐位（`M2_FLAGS.bit6 = 0x40`，受 Canary 保护）。
    ///
    /// 启用后在 `B12:0xA314` 将 `MMIO[0x486E][2:0]` 强制拉至 `/1`（比原厂 Mode 3/4 快 2×）并切高速 VCO `0x502F=0x00`。
    pub fn set_raw_dvd_clock_align(&mut self, enable: bool) -> Result<()> {
        if enable && !self.laser_policy.allow_live_write_modulation {
            return Err(HalError::Drive(
                "live write modulation is disabled; call enable_live_write_modulation() first"
                    .into(),
            ));
        }
        let cur = self.proto.read_mem8(regs::XDATA_M2_FLAGS)?;
        let next = if enable {
            self.arm_control_block_canaries()?;
            cur | regs::M2_FLAG_RAW_DVD_CLK
        } else {
            cur & !regs::M2_FLAG_RAW_DVD_CLK
        };
        Ok(self.proto.write_mem8(regs::XDATA_M2_FLAGS, next)?)
    }

    /// 读取光驱原厂完整 192 B `MODE SENSE(10) Page 0x2D` 参数表（保留 `RPM / track_pitch / ring_step_div / dpi / draw_modes`）。
    pub fn read_labelflash_mode_page(&mut self) -> Result<LabelFlashModePage2D> {
        Ok(self.proto.mode_sense_labelflash()?)
    }

    /// 完备版 LabelFlash / Phase B 流式直通入口（完全对齐 `labelflash-rs` / `lls.dll`）：
    /// 1. 先 `MODE SENSE(10) Page 0x2D` 读出原厂完整 192 B 参数表；
    /// 2. 武装 Guard Canary、`RAW_DIV_0/1`、`M2_FLAGS.bit4`（及可选 `bit6` DVD 时钟对齐）；
    /// 3. 发送 `PREVENT MEDIUM REMOVAL (0x1E)` 锁定仓门；
    /// 4. 精确突变 `page[0x02..0x08]`、`draw_mode_index`、`contrast` 后回写 `MODE SELECT(10)`。
    pub fn enter_labelflash_stream_mode(
        &mut self,
        contrast: u16,
        draw_mode_index: Option<usize>,
        div0: u8,
        div1: u8,
        align_dvd_clk: bool,
    ) -> Result<LabelFlashModePage2D> {
        if !self.laser_policy.allow_live_write_modulation {
            return Err(HalError::Drive(
                "live write modulation is disabled; call enable_live_write_modulation() first"
                    .into(),
            ));
        }
        let page = self.proto.mode_sense_labelflash()?;
        self.set_raw_bitstream_override(true, div0, div1)?;
        self.set_raw_dvd_clock_align(align_dvd_clk)?;
        let _ = self.proto.prevent_medium_removal(true);
        let payload = page.build_mode_select_payload(true, contrast, draw_mode_index, false)?;
        self.proto.mode_select_labelflash_raw(&payload)?;
        Ok(page)
    }

    /// 完备版 LabelFlash / Phase B `2448 B/扇区` 自动分块流式写入（每包自动切分 `<= 26` 扇区 = `63,648 B`）。
    ///
    /// 注意：硬件 `MMIO[0x4500] = 0x4C` 会经过 CD CIRC 交织器（`LABELFLASH_REQUIRES_CIRC == true`），
    /// 传入的 2448 B 扇区数据应先经 `CircDeinterleaver` 预解交织。
    pub fn write_labelflash_stream_2448(&mut self, start_lba: u32, data: &[u8]) -> Result<()> {
        if !self.laser_policy.allow_live_write_modulation {
            return Err(HalError::Drive(
                "live write modulation is disabled; call enable_live_write_modulation() first"
                    .into(),
            ));
        }
        if data.is_empty() || !data.len().is_multiple_of(LABELFLASH_SECTOR_BYTES) {
            return Err(HalError::Drive(format!(
                "LabelFlash stream data length {} must be a non-zero multiple of {} bytes",
                data.len(),
                LABELFLASH_SECTOR_BYTES
            )));
        }
        let chunk_bytes = LABELFLASH_MAX_WRITE_SECTORS * LABELFLASH_SECTOR_BYTES;
        let mut cur_lba = start_lba;
        for chunk in data.chunks(chunk_bytes) {
            self.proto.labelflash_write12_raw2448(cur_lba, chunk)?;
            cur_lba = cur_lba.wrapping_add((chunk.len() / LABELFLASH_SECTOR_BYTES) as u32);
        }
        Ok(())
    }

    /// 完备版 LabelFlash / Phase B 流式退出（`SYNCHRONIZE CACHE` → 保留原厂参数表回写 `enable=0` 免开仓清除 `bit 0x25.0` → 清零 `M2_FLAGS.bit4/bit6` → 解锁仓门）。
    pub fn exit_labelflash_stream_mode(&mut self, page: &LabelFlashModePage2D) -> Result<()> {
        let r_sync = mmc::synchronize_cache(self.proto.transport_mut(), false);
        let r_sel = page
            .build_mode_select_payload(false, page.contrast.max(1), None, false)
            .and_then(|p| self.proto.mode_select_labelflash_raw(&p))
            .map_err(HalError::from);
        let r_clk = self.set_raw_dvd_clock_align(false);
        let r_ovr = self.set_raw_bitstream_override(false, 0, 0);
        let _ = self.proto.prevent_medium_removal(false);
        r_sync?;
        r_sel?;
        r_clk?;
        r_ovr
    }

    /// 武装 Milestone 1/2 `TF2` 硬件级紧急断光看门狗。
    pub fn arm_watchdog(
        &mut self,
        check_focus: bool,
        check_spindle: bool,
        heartbeat_ticks: Option<u8>,
    ) -> Result<()> {
        self.arm_control_block_canaries()?;
        let mut flags = regs::WD_FLAG_ENABLE;
        if check_focus {
            flags |= regs::WD_FLAG_CHECK_FOCUS;
        }
        if check_spindle {
            flags |= regs::WD_FLAG_CHECK_SPINDLE;
        }
        if let Some(hb) = heartbeat_ticks {
            self.proto.write_mem8(regs::XDATA_WD_HEARTBEAT, hb)?;
            flags |= regs::WD_FLAG_CHECK_HEARTBEAT;
        }
        self.proto.write_mem8(regs::XDATA_WD_REASON, 0)?;
        Ok(self.proto.write_mem8(regs::XDATA_WD_FLAGS, flags)?)
    }

    /// 刷新看门狗心跳倒计时（喂狗）。
    pub fn kick_watchdog(&mut self, ticks: u8) -> Result<()> {
        Ok(self.proto.write_mem8(regs::XDATA_WD_HEARTBEAT, ticks)?)
    }

    /// 解除看门狗武装（恢复默认静默放行）。
    pub fn disarm_watchdog(&mut self) -> Result<()> {
        Ok(self.proto.write_mem8(regs::XDATA_WD_FLAGS, 0)?)
    }
}

impl<T: ScsiTransport> CalibrationHal for Mt1809Drive<T> {
    fn media_id(&mut self) -> Result<String> {
        self.read_dvdr_mid()
    }

    fn set_speed_kbps(&mut self, read_kbps: u16, write_kbps: u16) -> Result<()> {
        if matches!(self.sample_mode, SampleMode::UsbBlankLpp | SampleMode::UsbA814Snapshot) {
            return Ok(());
        }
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
            let lock_attempts = if self.sample_mode == SampleMode::UsbA814Snapshot { 40 } else { 12 };
            for attempt in 0..lock_attempts {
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
                } else if attempt + 1 < lock_attempts && !wake_delay.is_zero() {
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
        let mut guard = match mode {
            SampleMode::UsbBlankLpp | SampleMode::UsbA814Snapshot => {
                AngleTimerGuard::acquire_idle(&mut self.proto)?
            }
            _ => AngleTimerGuard::acquire(&mut self.proto)?,
        };
        let samples = match mode {
            SampleMode::UsbA814Snapshot => {
                timer::sample_window_a814(guard.bus(), epoch, fg0, window, max_samples)?
            }
            SampleMode::UsbBlankLpp => {
                timer::sample_window_usb(guard.bus(), epoch, fg0, psn0, window, max_samples)?
            }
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

impl<T: ScsiTransport> RawPsnAccessHal for Mt1809Drive<T> {
    fn raw_psn_read(&mut self, psn: u32, sector_count: u32) -> Result<Vec<u8>> {
        Ok(self.proto.raw_psn_read12(psn, sector_count)?)
    }

    fn raw_psn_write(&mut self, psn: u32, data: &[u8]) -> Result<()> {
        if psn < DVD_RAW_PSN_SAFE_MIN {
            return Err(HalError::Drive(format!(
                "refusing raw PSN write at 0x{psn:06X} below safe Lead-in floor 0x{DVD_RAW_PSN_SAFE_MIN:06X} (protects PCA/RMA)"
            )));
        }
        Ok(self.proto.raw_psn_write12(psn, data)?)
    }

    fn synchronize_cache(&mut self, immed: bool) -> Result<()> {
        mmc::synchronize_cache(self.proto.transport_mut(), immed)
    }
}
