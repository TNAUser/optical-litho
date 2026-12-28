//! ECMA-267 DVD-R 15-bit LFSR 预加扰引擎与极坐标光刻图案渲染器。

use std::f64::consts::PI;

use crate::{RenderGeometry, DVD_DATA_START_PSN};

pub const BRIGHT_EFM_BYTE: u8 = 0x00; // 低占空比亮区
pub const DARK_EFM_BYTE: u8 = 0x9B;   // 高占空比暗区
pub const SLICES_PER_SECTOR: usize = 16;
pub const SLICE_BYTES: usize = 2048 / SLICES_PER_SECTOR; // 128 B

/// ECMA-267 规范 16 种初始 LFSR 种子（对应 `(PSN >> 4) & 0x0F`）。
const ECMA267_SEEDS: [u16; 16] = [
    0x0001, 0x5500, 0x0002, 0x2A00, 0x0004, 0x5400, 0x0008, 0x2800,
    0x0010, 0x5000, 0x0020, 0x2000, 0x0040, 0x4000, 0x0080, 0x0003,
];

pub struct Ecma267Tables {
    pub bright: [[u8; 2048]; 16],
    pub dark: [[u8; 2048]; 16],
}

impl Ecma267Tables {
    /// 预计算 16 种 seed 对应的 2048 B 亮/暗预加扰扇区查找表。
    pub fn build() -> Self {
        let mut bright = [[0u8; 2048]; 16];
        let mut dark = [[0u8; 2048]; 16];
        for (seed_idx, &init) in ECMA267_SEEDS.iter().enumerate() {
            let mut lfsr = init;
            for b in 0..2048 {
                let key = (lfsr & 0xFF) as u8;
                bright[seed_idx][b] = BRIGHT_EFM_BYTE ^ key;
                dark[seed_idx][b] = DARK_EFM_BYTE ^ key;
                // ECMA-267 15-bit LFSR: x^15 + x^11 + 1，每字节推进 8 bit
                for _ in 0..8 {
                    let fb = ((lfsr >> 14) ^ (lfsr >> 10)) & 1;
                    lfsr = ((lfsr << 1) | fb) & 0x7FFF;
                }
            }
        }
        Self { bright, dark }
    }
}

/// 极坐标光刻图案采样抽象 `(r_mm, theta_rad) -> intensity in [0.0, 1.0]`。
pub trait PolarPattern: Sync {
    fn sample(&self, r_mm: f64, theta_rad: f64) -> f64;
}

/// DiscImageStudio 1:1 同款精细标定网格（4 条正交细十字线 + 8 个 4 mm 等距细同心圆环 28..56 mm）。
pub struct DiscImageCalibrationReticle;

impl PolarPattern for DiscImageCalibrationReticle {
    fn sample(&self, r_mm: f64, theta_rad: f64) -> f64 {
        if !(24.5..=57.8).contains(&r_mm) {
            return 0.0;
        }
        // 4 条正交细十字线（半宽 0.25 mm）
        let sector = 0.5 * PI;
        let rel = theta_rad.rem_euclid(sector);
        let dist = rel.min(sector - rel);
        if dist * r_mm <= 0.25 {
            return 1.0;
        }
        // 8 个细同心圆环（28, 32, ..., 56 mm，宽 0.35 mm）
        if (27.5..=56.5).contains(&r_mm) {
            let rem = (r_mm - 28.0).rem_euclid(4.0);
            if rem.min(4.0 - rem) <= 0.175 {
                return 1.0;
            }
        }
        0.0
    }
}

/// 实时渲染单个 16 扇区（32 KB）DVD-R ECC 块（128 字节子扇区精度，零堆分配拷贝）。
/// Pass a prepared [crate::LinearSpiral] for variable pitch, or a [crate::SpiralModel]
/// for constant pitch. The entire block must lie within the fitted medium.
pub fn render_ecc_block<P: PolarPattern>(
    model: &impl RenderGeometry,
    pattern: &P,
    lba_start: u32,
    tables: &Ecma267Tables,
    out_32kb: &mut [u8; 32_768],
) {
    let psn_start = lba_start + DVD_DATA_START_PSN;
    let seed = ((psn_start >> 4) & 0x0F) as usize;
    let b_sec = &tables.bright[seed];
    let d_sec = &tables.dark[seed];

    let n0 = lba_start as f64;
    let (r0, th0) = model.position(n0);
    let (r16, th16) = model.position(n0 + 16.0);
    let total_slices = (16 * SLICES_PER_SECTOR) as f64;
    let dr_per_slice = (r16 - r0) / total_slices;
    let two_pi = 2.0 * PI;
    let dth_per_slice = (th16 - th0) / total_slices;

    let mut idx = 0usize;
    for sec in 0..16 {
        let base = sec * 2048;
        for sl in 0..SLICES_PER_SECTOR {
            let pos = (idx as f64) + 0.5;
            let r = r0 + pos * dr_per_slice;
            let th = (th0 + pos * dth_per_slice).rem_euclid(two_pi);
            let off = sl * SLICE_BYTES;
            let src = if pattern.sample(r, th) > 0.5 {
                d_sec
            } else {
                b_sec
            };
            out_32kb[base + off..base + off + SLICE_BYTES]
                .copy_from_slice(&src[off..off + SLICE_BYTES]);
            idx += 1;
        }
    }
}
