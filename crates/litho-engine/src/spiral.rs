//! DVD-R 物理阿基米德螺旋几何模型与抗混叠非均匀锚点生成器。

use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

pub const DVD_NOMINAL_SECTOR_LEN_MM: f64 = 5.1621; // 38,688 bits * 0.13343 um
pub const DVD_NOMINAL_R0_MM: f64 = 24.0;
pub const DVD_NOMINAL_PITCH_UM: f64 = 0.74;
pub const DVD_DATA_START_PSN: u32 = 0x030000;
pub const DVD_DEFAULT_TOTAL_SECTORS: u32 = 2_295_104; // Standard DVD-R (0x230540)

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct PhaseAnchor {
    /// 相对数据区起点 `0x030000` 的扇区偏移 `n`（已补偿硬件流水线延迟）。
    pub n: f64,
    /// 展开后的累积物理圈数 `Phi(n)`（小数部分即物理主轴相位 `theta / 2pi`）。
    pub phi_rev: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SpiralModel {
    /// `n = 0` (`PSN = 0x030000`) 处的每圈扇区数 `S0` (sec/rev)。
    pub s0: f64,
    /// `d(S^2)/dn = 4*pi*p / l_s` (sec/rev^2)。
    pub k: f64,
    #[serde(default = "default_psn_start")]
    pub psn_start: u32,
    #[serde(default)]
    pub theta0_rad: f64,
    #[serde(default = "default_sector_len_mm")]
    pub sector_len_mm: f64,
    #[serde(default)]
    pub media_id: String,
    #[serde(default)]
    pub phase_anchors: Vec<PhaseAnchor>,
}

fn default_psn_start() -> u32 {
    DVD_DATA_START_PSN
}

fn default_sector_len_mm() -> f64 {
    DVD_NOMINAL_SECTOR_LEN_MM
}

impl SpiralModel {
    pub fn nominal_dvdr() -> Self {
        let s0 = (2.0 * PI * DVD_NOMINAL_R0_MM) / DVD_NOMINAL_SECTOR_LEN_MM;
        let k = (4.0 * PI * (DVD_NOMINAL_PITCH_UM * 1e-3)) / DVD_NOMINAL_SECTOR_LEN_MM;
        Self {
            s0,
            k,
            psn_start: DVD_DATA_START_PSN,
            theta0_rad: 0.0,
            sector_len_mm: DVD_NOMINAL_SECTOR_LEN_MM,
            media_id: "NOMINAL_DVDR".to_string(),
            phase_anchors: Vec::new(),
        }
    }

    #[inline]
    pub fn sectors_per_rev(&self, n: f64) -> f64 {
        (self.s0 * self.s0 + self.k * n).sqrt()
    }

    /// 精确解析累积圈数 `Phi(n) = (2/K) * (sqrt(S0^2 + K*n) - S0)`。
    #[inline]
    pub fn revolutions_analytic(&self, n: f64) -> f64 {
        (2.0 / self.k) * (self.sectors_per_rev(n) - self.s0)
    }

    #[inline]
    pub fn angle_rad(&self, n: f64) -> f64 {
        (2.0 * PI * self.revolutions_analytic(n) + self.theta0_rad).rem_euclid(2.0 * PI)
    }

    #[inline]
    pub fn radius_mm(&self, n: f64) -> f64 {
        self.sectors_per_rev(n) * self.sector_len_mm / (2.0 * PI)
    }

    #[inline]
    pub fn r0_mm(&self) -> f64 {
        self.s0 * self.sector_len_mm / (2.0 * PI)
    }

    #[inline]
    pub fn pitch_um(&self) -> f64 {
        (self.k * self.sector_len_mm / (4.0 * PI)) * 1e3
    }

    #[inline]
    pub fn n_from_radius_mm(&self, r_mm: f64) -> f64 {
        let s = (2.0 * PI * r_mm) / self.sector_len_mm;
        (s * s - self.s0 * self.s0) / self.k
    }
}

/// 生成非均匀抗混叠标定锚点 LBA 列表（`u^1.55` 内圈加密拉伸 + 黄金角微扰，
/// 既彻底消除整数圈 Nyquist 混叠，又将约 1/3 锚点密集覆盖到对 `r0` 最敏感的 24..32 mm 内圈）。
/// 所有返回的 LBA 均严格对齐到 `0x10`（16 扇区 ECC 块边界）且严格递增去重。
pub fn generate_anchor_lbas(count: usize, lba_start: u32, lba_end: u32) -> Vec<u32> {
    assert!(count >= 4, "Anchor count must be >= 4");
    assert!(lba_end > lba_start, "lba_end must be greater than lba_start");

    let nom = SpiralModel::nominal_dvdr();
    let r_start = nom.radius_mm(lba_start as f64);
    let r_end = nom.radius_mm(lba_end as f64);

    let mut lbas = Vec::with_capacity(count);
    for i in 0..count {
        let u = (i as f64) / ((count - 1) as f64);
        let t = if i > 0 && i + 1 < count {
            (u.powf(1.55) + 0.012 * ((i as f64) * 2.399_963_229_728_653).sin()).clamp(0.005, 0.995)
        } else {
            u
        };
        let r = r_start + t * (r_end - r_start);
        let n = (nom.n_from_radius_mm(r).round() as i64)
            .clamp(lba_start as i64, lba_end as i64) as u32;
        let aligned = (n / 0x10) * 0x10;
        lbas.push(aligned);
    }
    lbas.sort_unstable();
    lbas.dedup();
    lbas
}
