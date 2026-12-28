//! [2. 底层驱动区] 光驱硬件能力封装（芯片无关 Trait + MT1809 等具体实现）。
//!
//! 职责：
//! - 封装 14-bit 硬件角度定时器（RAII 自动恢复寄存器）、3 字节极简 LPP 轮询
//! - 封装零冲突激光功率调制（XDATA 0x8A27 触发）、WSG 脉宽、RF/Beta 光学扫描
//! - 封装标准 MMC 控制与介质信息读取

pub mod mmc;
pub mod mt1809;

use litho_transport::TransportError;
use serde::{Deserialize, Serialize};
use thiserror::Error;

pub use mmc::{DriveInfo, InquiryInfo};
pub use mt1809::laser::{
    ClvWriteSpeed, DiscStrategyDescriptor, LaserControlPolicy, LiveWritePsn, WsgPulseSnapshot,
};
pub use mt1809::servo_dsp::{RfEnvelope, RfEnvelopeMode};
pub use mt1809::timer::{AngleTimerGuard, SampleMode};
pub use mt1809::{Mt1809Drive, PowerGateMode};
pub use litho_transport::{
    AtomicTelemetryPacket, DramRecordSummary, DramWaveformSample, LABELFLASH_MAIN_CHANNEL_BYTES,
    LABELFLASH_MAX_WRITE_SECTORS, LABELFLASH_REQUIRES_CIRC, LABELFLASH_SECTOR_BYTES,
    LABELFLASH_SUBCHANNEL_BYTES, LabelFlashDrawMode, LabelFlashModePage2D, LutConfigAck,
};

#[derive(Debug, Error)]
pub enum HalError {
    #[error(transparent)]
    Transport(#[from] TransportError),
    #[error("Drive capability error: {0}")]
    Drive(String),
    #[error("angle timer active {stage} (mode=0x{mode:02X}, counter_hi=0x{high:02X})")]
    TimerBusy { stage: &'static str, mode: u8, high: u8 },
}

pub type Result<T> = std::result::Result<T, HalError>;

/// 单次硬件循轨采样点（由驱动层以芯片最优方式采集并对齐时间戳）。
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct TrackingSample {
    pub timestamp_s: f64,
    pub psn: u32,
    pub rpm: f64,
    /// 归一化物理主轴角度 `[0.0, 1.0)`，负值表示不可用。
    pub angle_frac: f64,
}

/// 光驱免刻录标定所需的最小硬件能力 Trait（上层标定算法只依赖此 Trait，完全芯片无关）。
pub trait CalibrationHal {
    fn media_id(&mut self) -> Result<String>;
    fn set_speed_kbps(&mut self, read_kbps: u16, write_kbps: u16) -> Result<()>;
    fn seek_lba(&mut self, lba: u32) -> Result<()>;
    fn sample_window(
        &mut self,
        lba: u32,
        settle_s: f64,
        window_s: f64,
    ) -> Result<Vec<TrackingSample>>;
}

/// 光学反射率与 RF/Beta 质量扫描能力 Trait（芯片无关）。
pub trait OpticalScanHal {
    fn read_rf_envelope(&mut self) -> Result<RfEnvelope>;
    fn read_sbad_dc(&mut self) -> Result<u16>;
}

/// DVD-R Raw PSN 原始写入默认安全下界（Lead-in 首个 16-扇区对齐安全起点 `0x023000`，严防误伤 `PSN < 0x022FA0` 的 PCA/RMA 校准区）。
pub const DVD_RAW_PSN_SAFE_MIN: u32 = 0x02_3000;

/// 原始物理扇区（Raw PSN）读写与缓存落盘能力 Trait（芯片无关；用于 Lead-in / 外圈超刻 / 任意 PSN 分段试烧）。
pub trait RawPsnAccessHal {
    fn raw_psn_read(&mut self, psn: u32, sector_count: u32) -> Result<Vec<u8>>;
    fn raw_psn_write(&mut self, psn: u32, data: &[u8]) -> Result<()>;
    fn synchronize_cache(&mut self, immed: bool) -> Result<()>;
}

/// 在线连续灰度激光功率调制与写策略控制能力 Trait（芯片无关）。
pub trait LaserModulationHal {
    fn disable_ropc(&mut self) -> Result<()>;
    fn set_write_power_atomic(
        &mut self,
        bias: u16,
        peak: u16,
        wait_ack: bool,
    ) -> Result<(u16, u16)>;
    fn read_live_write_psn(&mut self) -> Result<LiveWritePsn>;
    fn force_4x_clv(&mut self) -> Result<()>;
    fn override_disc_idx(&mut self, idx: u8) -> Result<()>;
}
