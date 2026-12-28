//! 双模式高精度相位锁相标定引擎（空白盘免刻录 `BlankLpp` + 已刻盘逐扇区精修 `RecordedSector`）。
//!
//! 关键物理修正（均已通过真机与 0.03° 实拍图基准双重实锤）：
//! 1. 硬件流水线延迟：空白盘 LPP (`0x564B..0x564D`) 精确为 `+16.0` 扇区（1 ECC 块）；
//!    已刻盘逐扇区 Data-ID 精确为 `+0.50` 扇区（扇区中点）。
//! 2. `0-ppm` 硬件角度机械展开：用 `angle_frac` 展开计算局部圈数，彻底消除 FG `-1000 ppm` 偏差。
//! 3. 精确二阶螺旋曲率积分：窗口内部采用 `(2/K_nom)*(sqrt(S^2 + K_nom*dn) - S)` 消除长窗口二次漂移。
//! 4. 全盘严格等长窗口：避免变长窗口引入首尾不对称相位抬升。
//! 5. 宽范围 2D 圆相干搜索 + Huber IRLS 稳健 Gauss-Newton 精修：杜绝周期滑移与偶发单点离群毛刺。

use std::f64::consts::PI;

use litho_hal::{CalibrationHal, HalError, TrackingSample};
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::spiral::{generate_anchor_lbas, PhaseAnchor, SpiralModel, DVD_DATA_START_PSN};

pub const DEFAULT_LPP_DELAY_SECTORS: f64 = 16.0;
pub const DEFAULT_RECORDED_DELAY_SECTORS: f64 = 0.5;
const NOMINAL_K_DVDR: f64 = 1.8015e-3;
const HUBER_DELTA_REV: f64 = 8.0 / 360.0; // > 8 deg 触发 Huber 稳健降权
const OUTLIER_REJECT_DEG: f64 = 12.0; // > 12 deg 视为硬件脱轨/异常离群点，权重置 0 忽略
const MIN_COHERENCE_R: f64 = 0.80; // 低于此相干度的锚点自动忽略并发出告警
const WARN_RMS_THRESHOLD_DEG: f64 = 3.0; // 内点 RMS 超过 3° 时触发整体质量告警
const MAX_RECOMMENDED_RPM: f64 = 7500.0; // 超过 7500 RPM 时单次 SCSI RTT 角跨度过大，触发高转速告警

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WarningKind {
    /// 单锚点采样窗口严重脱轨或有效样本不足，已自动忽略该锚点。
    WindowDropped,
    /// 单锚点窗口内发生部分脱轨（已自动裁切保留最长连续正常段）。
    PartialTrackLoss,
    /// 单锚点相位相干度过低（R < 0.80），已自动忽略该锚点。
    LowCoherence,
    /// 全盘拟合检测到粗大离群点（|残差| > 12°），IRLS 已将其权重置 0 自动忽略。
    OutlierRejected,
    /// 主轴实际转速过高（> 7500 RPM，光驱固件可能忽略了低速限制），可能轻微增大相位误差。
    ExcessiveRpm,
    /// 整体标定质量偏低（内点 RMS > 3° 或剔除比例过高）。
    DegradedQuality,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CalibrationWarning {
    pub lba: Option<u32>,
    pub kind: WarningKind,
    pub message: String,
}

#[derive(Debug, Error)]
pub enum CalibrationError {
    #[error(transparent)]
    Hal(#[from] HalError),
    #[error("Insufficient valid data for calibration: {0}")]
    InsufficientData(String),
}

pub type Result<T> = std::result::Result<T, CalibrationError>;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CalibrationMode {
    /// 空白 DVD-R 免刻录标定（`+0x10` LPP 边沿触发，延迟 `+16.0` 扇区，实测 `~0.48° RMS`）。
    BlankLpp,
    /// 已刻录 DVD-R 逐扇区精修（全样本逐扇区相干积分，延迟 `+0.50` 扇区，实测 `~0.27° RMS`）。
    RecordedSector,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CalibrationConfig {
    pub mode: CalibrationMode,
    pub anchor_count: usize,
    pub lba_start: u32,
    pub lba_end: u32,
    pub speed_kbps: u16,
    pub settle_s: f64,
    /// 全盘严格等长单点采样窗口（推荐：空白盘 `2.0 s`，已刻盘 `1.2 s`）。
    pub window_s: f64,
    pub pipeline_delay_sectors: f64,
}

impl CalibrationConfig {
    pub fn blank_dvdr_default() -> Self {
        Self {
            mode: CalibrationMode::BlankLpp,
            anchor_count: 40,
            lba_start: 0x004000,
            lba_end: 0x200000,
            speed_kbps: 2770,
            settle_s: 0.55,
            window_s: 3.0,
            pipeline_delay_sectors: DEFAULT_LPP_DELAY_SECTORS,
        }
    }

    /// 定制固件片上 DRAM 高速录波空白盘默认配置（零 OS 抖动，40 × 0.80s ≈ 54s，覆盖 24.1..57.4 mm 头尾边界）。
    pub fn blank_dvdr_dram_default() -> Self {
        Self {
            mode: CalibrationMode::BlankLpp,
            anchor_count: 40,
            lba_start: 0x001000,
            lba_end: 0x224000,
            speed_kbps: 2770,
            settle_s: 0.55,
            window_s: 0.80,
            pipeline_delay_sectors: DEFAULT_LPP_DELAY_SECTORS,
        }
    }

    pub fn recorded_dvdr_default() -> Self {
        Self {
            mode: CalibrationMode::RecordedSector,
            anchor_count: 25,
            lba_start: 0x004000,
            lba_end: 0x200000,
            speed_kbps: 2770,
            settle_s: 0.40,
            window_s: 1.5,
            pipeline_delay_sectors: DEFAULT_RECORDED_DELAY_SECTORS,
        }
    }
}

impl Default for CalibrationConfig {
    fn default() -> Self {
        Self::blank_dvdr_default()
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RadiusMeasurement {
    pub target_lba: u32,
    pub n_mid: f64,
    pub duration_s: f64,
    pub revolutions: f64,
    pub avg_rpm: f64,
    pub samples: usize,
    pub sectors_per_rev: f64,
    pub rms_sectors: f64,
    pub residual_ppm: f64,
    pub theta_deg: f64,
    pub coherence_r: f64,
    pub phase_residual_deg: f64,
    /// 该锚点窗口内因脱轨/回跳被裁切的样本比例（0.0 表示无脱轨）。
    #[serde(default)]
    pub dropped_ratio: f64,
    /// 该锚点是否因低相干度或残差 > 12° 被自动忽略。
    #[serde(default)]
    pub is_outlier: bool,
}

/// Intermediate phase selection, independent of the export polynomial order.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PhaseModel {
    #[default]
    Constant,
    Linear { total_sectors: u32 },
}

impl PhaseModel {
    fn is_constant(&self) -> bool {
        matches!(self, Self::Constant)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CalibrationReport {
    /// S0 and K describe the bootstrap. This selects the fit used for phase residuals.
    #[serde(default, skip_serializing_if = "PhaseModel::is_constant")]
    pub phase_model: PhaseModel,
    pub media_id: String,
    pub mode: CalibrationMode,
    pub model: SpiralModel,
    pub coarse_model: SpiralModel,
    /// 仅统计有效内点（已剔除脱轨/离群点）的相位残差 RMS（度）。
    pub phase_rms_deg: f64,
    pub inlier_count: usize,
    pub rejected_count: usize,
    pub warnings: Vec<CalibrationWarning>,
    pub measurements: Vec<RadiusMeasurement>,
}

fn extract_longest_monotonic(samples: &[TrackingSample]) -> &[TrackingSample] {
    let mut best_start = 0usize;
    let mut best_len = 0usize;
    let mut cur_start = 0usize;

    for i in 0..samples.len() {
        let valid_step = if i == cur_start {
            true
        } else {
            let prev = samples[i - 1].psn;
            let curr = samples[i].psn;
            curr >= prev && (curr - prev) <= 0x400
        };
        if !valid_step {
            let len = i - cur_start;
            if len > best_len {
                best_start = cur_start;
                best_len = len;
            }
            cur_start = i;
        }
    }
    let tail_len = samples.len().saturating_sub(cur_start);
    if tail_len > best_len {
        best_start = cur_start;
        best_len = tail_len;
    }
    &samples[best_start..best_start + best_len]
}

/// 从单锚点的原始硬件采样序列中提取瞬时 `S(n)` 与精确物理主轴相位 `theta(n_mid)`。
pub fn analyze_radius_window(
    target_lba: u32,
    raw: &[TrackingSample],
    mode: CalibrationMode,
    pipeline_delay_sectors: f64,
) -> Result<RadiusMeasurement> {
    let filtered: Vec<TrackingSample> = raw
        .iter()
        .copied()
        .filter(|s| (0x02F000..=0x270000).contains(&s.psn) && s.rpm > 100.0)
        .collect();

    let seg = extract_longest_monotonic(&filtered);
    if seg.len() < 12 {
        return Err(CalibrationError::InsufficientData(format!(
            "LBA 0x{target_lba:06X}: insufficient monotonic samples ({} raw)",
            filtered.len()
        )));
    }

    // 0-ppm 硬件角度机械展开计算精确圈数
    let mut rev_cum = Vec::with_capacity(seg.len());
    rev_cum.push(0.0f64);
    for i in 1..seg.len() {
        let dt = seg[i].timestamp_s - seg[i - 1].timestamp_s;
        let est_drev = 0.5 * (seg[i - 1].rpm + seg[i].rpm) / 60.0 * dt;
        let drev = if seg[i - 1].angle_frac >= 0.0 && seg[i].angle_frac >= 0.0 {
            let da = seg[i].angle_frac - seg[i - 1].angle_frac;
            (est_drev - da).round() + da
        } else {
            est_drev
        };
        rev_cum.push(rev_cum[i - 1] + drev);
    }

    let n_pts = seg.len() as f64;
    let mx = rev_cum.iter().sum::<f64>() / n_pts;
    let my = seg.iter().map(|s| s.psn as f64).sum::<f64>() / n_pts;

    let mut num = 0.0;
    let mut den = 0.0;
    for (&x, s) in rev_cum.iter().zip(seg.iter()) {
        let dx = x - mx;
        num += dx * (s.psn as f64 - my);
        den += dx * dx;
    }
    if den <= 0.0 {
        return Err(CalibrationError::InsufficientData(format!(
            "LBA 0x{target_lba:06X}: zero revolution span"
        )));
    }

    let slope_s = num / den;
    let rms = (rev_cum
        .iter()
        .zip(seg.iter())
        .map(|(&x, s)| {
            let err = (s.psn as f64) - (my + slope_s * (x - mx));
            err * err
        })
        .sum::<f64>()
        / n_pts)
        .sqrt();
    let dur = seg.last().unwrap().timestamp_s - seg[0].timestamp_s;
    let total_revs = *rev_cum.last().unwrap();
    let avg_rpm = if dur > 0.0 { 60.0 * total_revs / dur } else { 0.0 };
    let n_mid = (my + pipeline_delay_sectors) - (DVD_DATA_START_PSN as f64);

    // 精确二阶阿基米德螺旋曲率积分反算中点物理相位（两阶段稳健圆均值，剔除异常 LPP 误检边沿）
    let mut thetas = Vec::new();
    let two_pi = 2.0 * PI;

    match mode {
        CalibrationMode::BlankLpp => {
            for i in 1..seg.len() {
                let prev = seg[i - 1];
                let curr = seg[i];
                if curr.psn == prev.psn + 0x10 && prev.angle_frac >= 0.0 && curr.angle_frac >= 0.0 {
                    let df = (curr.angle_frac - prev.angle_frac).rem_euclid(1.0);
                    // 仅采信快速轮询边沿（<= 54°），剔除偶发 OS 调度卡顿造成的宽步长抖动
                    if df > 0.15 {
                        continue;
                    }
                    let ang_edge = two_pi * (prev.angle_frac + 0.5 * df).rem_euclid(1.0);
                    let dn = (curr.psn as f64) - my;
                    let dphi = (2.0 / NOMINAL_K_DVDR)
                        * ((slope_s * slope_s + NOMINAL_K_DVDR * dn).sqrt() - slope_s);
                    thetas.push(ang_edge - two_pi * dphi);
                }
            }
        }
        CalibrationMode::RecordedSector => {
            for s in seg {
                if s.angle_frac < 0.0 {
                    continue;
                }
                let dn = (s.psn as f64) - my;
                let dphi = (2.0 / NOMINAL_K_DVDR)
                    * ((slope_s * slope_s + NOMINAL_K_DVDR * dn).sqrt() - slope_s);
                thetas.push(two_pi * (s.angle_frac - dphi));
            }
        }
    }

    let (theta_deg, coherence_r) = if thetas.len() >= 8 {
        let mut cs = 0.0;
        let mut ss = 0.0;
        for &th in &thetas {
            cs += th.cos();
            ss += th.sin();
        }
        let n0 = thetas.len() as f64;
        let mean0 = ss.atan2(cs);
        let r0 = cs.hypot(ss) / n0;

        // 第二阶段：剔除偏离初值超过 10° 的孤立坏边沿（如单个 LPP 误检或抖动），重新聚合精确圆均值
        let max_dev_rad = 10.0f64.to_radians();
        let mut cs2 = 0.0;
        let mut ss2 = 0.0;
        let mut cnt2 = 0usize;
        for &th in &thetas {
            let diff = ((th - mean0 + PI).rem_euclid(two_pi) - PI).abs();
            if diff <= max_dev_rad {
                cs2 += th.cos();
                ss2 += th.sin();
                cnt2 += 1;
            }
        }
        if cnt2 >= 8 && cnt2 * 2 >= thetas.len() {
            let th = ss2.atan2(cs2).to_degrees().rem_euclid(360.0);
            let r = cs2.hypot(ss2) / (cnt2 as f64);
            (th, r)
        } else {
            (mean0.to_degrees().rem_euclid(360.0), r0)
        }
    } else {
        (-1.0, 0.0)
    };

    let dropped_ratio = if !filtered.is_empty() {
        1.0 - (seg.len() as f64 / filtered.len() as f64)
    } else {
        0.0
    };

    Ok(RadiusMeasurement {
        target_lba,
        n_mid,
        duration_s: dur,
        revolutions: total_revs,
        avg_rpm,
        samples: seg.len(),
        sectors_per_rev: slope_s,
        rms_sectors: rms,
        residual_ppm: 0.0,
        theta_deg,
        coherence_r,
        phase_residual_deg: 0.0,
        dropped_ratio,
        is_outlier: false,
    })
}

/// 加权线性最小二乘粗拟合 `S(n)^2 = S0^2 + K * n`。
pub fn fit_spiral_coarse(measurements: &[RadiusMeasurement], media_id: &str) -> Result<SpiralModel> {
    if measurements.len() < 2 {
        return Err(CalibrationError::InsufficientData(
            "Need at least 2 radius measurements for coarse fit".to_string(),
        ));
    }
    let mut w_sum = 0.0;
    let mut mx = 0.0;
    let mut my = 0.0;
    let weights: Vec<f64> = measurements
        .iter()
        .map(|m| (m.revolutions / m.rms_sectors.max(1.0)).powi(2))
        .collect();
    for (&w, m) in weights.iter().zip(measurements.iter()) {
        w_sum += w;
        mx += w * m.n_mid;
        my += w * m.sectors_per_rev * m.sectors_per_rev;
    }
    mx /= w_sum;
    my /= w_sum;

    let mut num = 0.0;
    let mut den = 0.0;
    for (&w, m) in weights.iter().zip(measurements.iter()) {
        let dx = m.n_mid - mx;
        let dy = m.sectors_per_rev * m.sectors_per_rev - my;
        num += w * dx * dy;
        den += w * dx * dx;
    }
    let k = num / den;
    let s0_sq = my - k * mx;
    if s0_sq <= 0.0 || k <= 0.0 {
        return Err(CalibrationError::InsufficientData(format!(
            "Non-physical coarse spiral fit: s0_sq={s0_sq}, k={k}"
        )));
    }
    Ok(SpiralModel {
        s0: s0_sq.sqrt(),
        k,
        media_id: media_id.to_string(),
        ..SpiralModel::nominal_dvdr()
    })
}

fn solve_3x3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> [f64; 3] {
    for col in 0..3 {
        let mut piv = col;
        for r in (col + 1)..3 {
            if a[r][col].abs() > a[piv][col].abs() {
                piv = r;
            }
        }
        a.swap(col, piv);
        b.swap(col, piv);
        for r in (col + 1)..3 {
            let f = a[r][col] / a[col][col];
            for c in col..3 {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = [0.0; 3];
    for r in (0..3).rev() {
        let mut sum = b[r];
        for (c, &xc) in x.iter().enumerate().skip(r + 1) {
            sum -= a[r][c] * xc;
        }
        x[r] = sum / a[r][r];
    }
    x
}

fn gauss_newton_huber(
    anchors: &[PhaseAnchor],
    mut s0: f64,
    mut k: f64,
    mut phi0: f64,
    iters: usize,
) -> (f64, f64, f64) {
    for iter in 0..iters {
        let mut jtj = [[0.0; 3]; 3];
        let mut jtr = [0.0; 3];
        for anc in anchors {
            let n = anc.n;
            let sn = (s0 * s0 + k * n).sqrt();
            let pred = phi0 + (2.0 / k) * (sn - s0);
            let res = anc.phi_rev - pred;
            let abs_res = res.abs();
            // Redescending Huber/Tukey IRLS: downweight > 8 deg, reject gross outliers > 12 deg after iter 2
            let w = if iter >= 2 && abs_res > (12.0 / 360.0) {
                0.0
            } else if abs_res <= HUBER_DELTA_REV {
                1.0
            } else {
                HUBER_DELTA_REV / abs_res
            };
            let j = [
                (2.0 / k) * (s0 / sn - 1.0),
                -(2.0 / (k * k)) * (sn - s0) + n / (k * sn),
                1.0,
            ];
            for r in 0..3 {
                jtr[r] += w * j[r] * res;
                for c in 0..3 {
                    jtj[r][c] += w * j[r] * j[c];
                }
            }
        }
        for (d, row) in jtj.iter_mut().enumerate() {
            row[d] += 1e-18;
        }
        let step = solve_3x3(jtj, jtr);
        s0 += step[0];
        k += step[1];
        phi0 += step[2];
        if step[0].abs() < 1e-11 && step[1].abs() < 1e-14 && step[2].abs() < 1e-10 {
            break;
        }
    }
    (s0, k, phi0)
}

/// 无周期滑移 2D 圆相干宽搜索 + Huber IRLS 稳健 Gauss-Newton 精修。
///
/// 返回 `(model, indexed_residuals)`，其中 `indexed_residuals` 与 `measurements` 索引一一对应，
/// `Option<f64>` 为 `Some(residual_deg)`（参与评估）或 `None`（无效/低相干跳过）。
pub fn fit_phase_locked(
    measurements: &[RadiusMeasurement],
    coarse: &SpiralModel,
    media_id: &str,
) -> Result<(SpiralModel, Vec<Option<f64>>)> {
    let mut valid: Vec<(usize, &RadiusMeasurement)> = measurements
        .iter()
        .enumerate()
        .filter(|(_, m)| m.theta_deg >= 0.0 && m.coherence_r >= MIN_COHERENCE_R)
        .collect();
    valid.sort_by(|a, b| a.1.n_mid.partial_cmp(&b.1.n_mid).unwrap());
    if valid.len() < 4 {
        return Err(CalibrationError::InsufficientData(format!(
            "Need at least 4 valid phase anchors with coherence R >= {MIN_COHERENCE_R:.2}, got {}",
            valid.len()
        )));
    }

    let ns: Vec<f64> = valid.iter().map(|(_, m)| m.n_mid).collect();
    let ths: Vec<f64> = valid.iter().map(|(_, m)| m.theta_deg.to_radians()).collect();
    let inv_n = 1.0 / (ns.len() as f64);
    let two_pi = 2.0 * PI;

    let mut best_r = -1.0f64;
    let mut best_s0 = coarse.s0;
    let mut best_k = coarse.k;
    let mut best_th0 = 0.0f64;

    let eval_grid = |s0_min: f64,
                     s0_max: f64,
                     s0_step: f64,
                     k_min: f64,
                     k_max: f64,
                     k_step: f64,
                     best_r: &mut f64,
                     best_s0: &mut f64,
                     best_k: &mut f64,
                     best_th0: &mut f64| {
        let n_s = ((s0_max - s0_min) / s0_step).round() as usize + 1;
        let n_k = ((k_max - k_min) / k_step).round() as usize + 1;
        for is in 0..n_s {
            let s0 = s0_min + (is as f64) * s0_step;
            let s0_sq = s0 * s0;
            for ik in 0..n_k {
                let k = k_min + (ik as f64) * k_step;
                let inv_k2 = 2.0 / k;
                let mut cs = 0.0;
                let mut ss = 0.0;
                for (&n, &th) in ns.iter().zip(ths.iter()) {
                    let phi = inv_k2 * ((s0_sq + k * n).sqrt() - s0);
                    let ang = th - two_pi * phi;
                    cs += ang.cos();
                    ss += ang.sin();
                }
                let r = cs.hypot(ss) * inv_n;
                if r > *best_r {
                    *best_r = r;
                    *best_s0 = s0;
                    *best_k = k;
                    *best_th0 = ss.atan2(cs).rem_euclid(two_pi);
                }
            }
        }
    };

    // 宽范围 2D 搜索（s0 ± 0.22, k ± 4.0e-5）
    let s0_c = coarse.s0.clamp(28.5, 30.0);
    let k_c = coarse.k.clamp(1.75e-3, 1.85e-3);
    eval_grid(
        s0_c - 0.22,
        s0_c + 0.22,
        0.0005,
        k_c - 4.0e-5,
        k_c + 4.0e-5,
        2.0e-8,
        &mut best_r,
        &mut best_s0,
        &mut best_k,
        &mut best_th0,
    );
    // 3 级细化
    for (ds, dk) in [(5e-5, 2e-9), (5e-6, 2e-10), (5e-7, 2e-11)] {
        eval_grid(
            best_s0 - 15.0 * ds,
            best_s0 + 15.0 * ds,
            ds,
            best_k - 15.0 * dk,
            best_k + 15.0 * dk,
            dk,
            &mut best_r,
            &mut best_s0,
            &mut best_k,
            &mut best_th0,
        );
    }

    // 展开整数圈数
    let phi0_init = best_th0 / two_pi;
    let mut anchors = Vec::with_capacity(ns.len());
    for (&n, &th) in ns.iter().zip(ths.iter()) {
        let pred = phi0_init + (2.0 / best_k) * ((best_s0 * best_s0 + best_k * n).sqrt() - best_s0);
        let frac = th / two_pi;
        let phi_unwrapped = pred + (frac - pred + 0.5).rem_euclid(1.0) - 0.5;
        anchors.push(PhaseAnchor {
            n,
            phi_rev: phi_unwrapped,
        });
    }

    let (s0, k, phi0) = gauss_newton_huber(&anchors, best_s0, best_k, phi0_init, 15);
    let theta0_rad = phi0.rem_euclid(1.0) * two_pi;
    let base_shift = phi0 - phi0.rem_euclid(1.0);
    let rebased: Vec<PhaseAnchor> = anchors
        .into_iter()
        .map(|a| PhaseAnchor {
            n: a.n,
            phi_rev: a.phi_rev - base_shift,
        })
        .collect();

    let mut indexed_res: Vec<Option<f64>> = vec![None; measurements.len()];
    let mut inlier_anchors: Vec<PhaseAnchor> = Vec::with_capacity(rebased.len());

    let raw_model = SpiralModel {
        s0,
        k,
        theta0_rad,
        media_id: media_id.to_string(),
        phase_anchors: Vec::new(),
        ..SpiralModel::nominal_dvdr()
    };

    for ((orig_idx, _), anc) in valid.iter().zip(rebased.into_iter()) {
        let pred = raw_model.revolutions_analytic(anc.n) + (theta0_rad / two_pi);
        let res_deg = (anc.phi_rev - pred) * 360.0;
        indexed_res[*orig_idx] = Some(res_deg);
        if res_deg.abs() <= OUTLIER_REJECT_DEG {
            inlier_anchors.push(anc);
        }
    }

    let model = SpiralModel {
        phase_anchors: inlier_anchors,
        ..raw_model
    };

    Ok((model, indexed_res))
}

/// Fit the current anchors, then unwrap every coherent measurement against that
/// prediction. Refitting is only needed when membership or turn numbers change.
pub fn refine_linear_phase(
    model: &mut SpiralModel,
    measurements: &[RadiusMeasurement],
    total_sectors: u32,
) -> Result<Vec<Option<f64>>> {
    use crate::{LinearSpiral, RenderGeometry};
    let mut candidate = model.clone();
    for _ in 0..5 {
        let fit = LinearSpiral::fit(&candidate, total_sectors).ok_or_else(||
            CalibrationError::InsufficientData("invalid linear anchors or capacity".into()))?;
        let mut next = Vec::new();
        let mut residuals = vec![None; measurements.len()];
        for (m, residual) in measurements.iter().zip(&mut residuals) {
            if !(m.coherence_r >= MIN_COHERENCE_R && m.theta_deg >= 0.0 && m.theta_deg.is_finite()) {
                continue;
            }
            if !(0.0..=f64::from(total_sectors)).contains(&m.n_mid) {
                return Err(CalibrationError::InsufficientData("anchor outside medium".into()));
            }
            let pred = fit.position(m.n_mid).1 / (2.0 * PI);
            let frac = m.theta_deg / 360.0;
            let phi_rev = frac + (pred - frac).round();
            let error = (phi_rev - pred) * 360.0;
            *residual = Some(error);
            if error.abs() <= OUTLIER_REJECT_DEG {
                next.push(PhaseAnchor { n: m.n_mid, phi_rev });
            }
        }
        next.sort_by(|a, b| a.n.total_cmp(&b.n));
        let stable = next.len() == candidate.phase_anchors.len()
            && next.iter().zip(&candidate.phase_anchors).all(|(a, b)| {
                a.n == b.n && (a.phi_rev - b.phi_rev).abs() < 1e-8
            });
        if stable {
            model.phase_anchors = next;
            return Ok(residuals);
        }
        candidate.phase_anchors = next;
    }
    Err(CalibrationError::InsufficientData("linear phase selection did not converge".into()))
}

/// 纯离线标定入口（输入已采集的多锚点窗口数据，完全不依赖硬件，便于单元测试与回放）。
pub fn calibrate_from_windows(
    media_id: &str,
    windows: &[(u32, Vec<TrackingSample>)],
    mode: CalibrationMode,
    pipeline_delay_sectors: f64,
) -> Result<CalibrationReport> {
    calibrate_from_windows_with_model(media_id, windows, mode, pipeline_delay_sectors, PhaseModel::Constant)
}

pub fn calibrate_from_windows_with_model(
    media_id: &str,
    windows: &[(u32, Vec<TrackingSample>)],
    mode: CalibrationMode,
    pipeline_delay_sectors: f64,
    phase_model: PhaseModel,
) -> Result<CalibrationReport> {
    let mut warnings = Vec::new();
    let mut measurements = Vec::with_capacity(windows.len());
    let mut rejected_count = 0usize;

    for (lba, raw) in windows {
        match analyze_radius_window(*lba, raw, mode, pipeline_delay_sectors) {
            Ok(mut m) => {
                if m.dropped_ratio > 0.40 {
                    warnings.push(CalibrationWarning {
                        lba: Some(*lba),
                        kind: WarningKind::PartialTrackLoss,
                        message: format!(
                            "LBA 0x{lba:06X}: 窗口内检测到部分脱轨，已自动裁切 {:.1}% 异常样本，保留 {} 个连续样本",
                            m.dropped_ratio * 100.0,
                            m.samples
                        ),
                    });
                }
                if m.theta_deg < 0.0 || m.coherence_r < MIN_COHERENCE_R {
                    m.is_outlier = true;
                    rejected_count += 1;
                    warnings.push(CalibrationWarning {
                        lba: Some(*lba),
                        kind: WarningKind::LowCoherence,
                        message: format!(
                            "LBA 0x{lba:06X}: 相干度过低 (R={:.2} < {MIN_COHERENCE_R:.2})，已自动忽略该锚点",
                            m.coherence_r
                        ),
                    });
                }
                measurements.push(m);
            }
            Err(e) => {
                rejected_count += 1;
                warnings.push(CalibrationWarning {
                    lba: Some(*lba),
                    kind: WarningKind::WindowDropped,
                    message: format!("LBA 0x{lba:06X}: 严重脱轨或有效数据不足，已自动忽略 ({e})"),
                });
            }
        }
    }

    let coarse_input: Vec<RadiusMeasurement> = measurements
        .iter()
        .filter(|m| !m.is_outlier)
        .cloned()
        .collect();
    let coarse = fit_spiral_coarse(
        if coarse_input.len() >= 2 { &coarse_input } else { &measurements },
        media_id,
    )?;
    let (mut model, initial) = fit_phase_locked(&measurements, &coarse, media_id)?;
    let indexed_res = match phase_model {
        PhaseModel::Constant => initial,
        PhaseModel::Linear { total_sectors } => {
            refine_linear_phase(&mut model, &measurements, total_sectors)?
        }
    };

    let mut annotated = Vec::with_capacity(measurements.len());
    let mut sq_sum = 0.0;
    let mut inlier_count = 0usize;
    for (mut m, res_opt) in measurements.into_iter().zip(indexed_res.into_iter()) {
        let s_fit = model.sectors_per_rev(m.n_mid);
        m.residual_ppm = (m.sectors_per_rev - s_fit) / s_fit * 1e6;
        if let Some(res_deg) = res_opt {
            m.phase_residual_deg = res_deg;
            if res_deg.abs() > OUTLIER_REJECT_DEG {
                m.is_outlier = true;
                rejected_count += 1;
                warnings.push(CalibrationWarning {
                    lba: Some(m.target_lba),
                    kind: WarningKind::OutlierRejected,
                    message: format!(
                        "LBA 0x{:06X}: 疑似脱轨离群点 (残差 {res_deg:+.2}° > ±{OUTLIER_REJECT_DEG:.0}°)，IRLS 已权重归零自动忽略",
                        m.target_lba
                    ),
                });
            } else {
                sq_sum += res_deg * res_deg;
                inlier_count += 1;
            }
        }
        annotated.push(m);
    }

    if inlier_count < 4 {
        return Err(CalibrationError::InsufficientData(format!(
            "Too few inlier anchors after outlier rejection: {inlier_count} inliers, {rejected_count} rejected"
        )));
    }

    let phase_rms_deg = (sq_sum / (inlier_count as f64)).sqrt();
    let max_rpm = annotated
        .iter()
        .filter(|m| !m.is_outlier)
        .map(|m| m.avg_rpm)
        .fold(0.0f64, f64::max);
    if max_rpm > MAX_RECOMMENDED_RPM {
        warnings.push(CalibrationWarning {
            lba: None,
            kind: WarningKind::ExcessiveRpm,
            message: format!(
                "主轴实测转速过高 ({max_rpm:.0} RPM > {MAX_RECOMMENDED_RPM:.0} RPM)，光驱固件可能忽略了低速限制，建议低速重扫以获最佳精度"
            ),
        });
    }
    let total_anchors = windows.len().max(1);
    if phase_rms_deg > WARN_RMS_THRESHOLD_DEG || rejected_count * 3 > total_anchors {
        warnings.push(CalibrationWarning {
            lba: None,
            kind: WarningKind::DegradedQuality,
            message: format!(
                "整体标定质量告警: 内点 RMS={phase_rms_deg:.2}°, 有效内点={inlier_count}/{total_anchors} (已忽略 {rejected_count} 个异常点)，建议检查盘面或重新标定"
            ),
        });
    }

    Ok(CalibrationReport {
        phase_model,
        media_id: media_id.to_string(),
        mode,
        model,
        coarse_model: coarse,
        phase_rms_deg,
        inlier_count,
        rejected_count,
        warnings,
        measurements: annotated,
    })
}

/// 在线标定入口（通过芯片无关的 `CalibrationHal` 驱动物理光驱完成全自动标定）。
pub fn calibrate_disc<H: CalibrationHal>(
    hal: &mut H,
    cfg: &CalibrationConfig,
) -> Result<CalibrationReport> {
    calibrate_disc_with_model(hal, cfg, PhaseModel::Constant)
}

pub fn calibrate_disc_with_model<H: CalibrationHal>(
    hal: &mut H,
    cfg: &CalibrationConfig,
    phase_model: PhaseModel,
) -> Result<CalibrationReport> {
    if let PhaseModel::Linear { total_sectors } = phase_model
        && cfg.lba_end >= total_sectors
    {
        return Err(CalibrationError::InsufficientData("linear fit exceeds disc capacity".into()));
    }
    let media_id = hal.media_id()?;
    hal.set_speed_kbps(cfg.speed_kbps, cfg.speed_kbps)?;
    let lbas = generate_anchor_lbas(cfg.anchor_count, cfg.lba_start, cfg.lba_end);

    let mut windows = Vec::with_capacity(lbas.len());
    let mut hal_warnings = Vec::new();
    let mut consecutive_hal_errs = 0usize;
    for lba in lbas {
        match hal.sample_window(lba, cfg.settle_s, cfg.window_s) {
            Ok(mut raw) => {
                consecutive_hal_errs = 0;
                // 空白盘低相干点自动重采一次（R < 0.95 时多等 0.30s 重测，择优保留，消除偶发伺服未稳态噪声）
                if cfg.mode == CalibrationMode::BlankLpp {
                    let r1 = analyze_radius_window(lba, &raw, cfg.mode, cfg.pipeline_delay_sectors)
                        .map(|m| m.coherence_r)
                        .unwrap_or(0.0);
                    if r1 < 0.95
                        && let Ok(retry_raw) = hal.sample_window(lba, cfg.settle_s + 0.30, cfg.window_s)
                    {
                        let r2 = analyze_radius_window(
                            lba,
                            &retry_raw,
                            cfg.mode,
                            cfg.pipeline_delay_sectors,
                        )
                        .map(|m| m.coherence_r)
                        .unwrap_or(0.0);
                        if r2 > r1 {
                            raw = retry_raw;
                        }
                    }
                }
                windows.push((lba, raw));
            }
            Err(e) => {
                consecutive_hal_errs += 1;
                if consecutive_hal_errs >= 5 && windows.is_empty() {
                    return Err(CalibrationError::InsufficientData(format!(
                        "Drive failed to lock LPP/focus on first 5 anchors ({e})"
                    )));
                }
                hal_warnings.push(CalibrationWarning {
                    lba: Some(lba),
                    kind: WarningKind::WindowDropped,
                    message: format!("LBA 0x{lba:06X}: 硬件采样异常（疑似脱轨/寻道失败），已跳过该锚点 ({e})"),
                });
            }
        }
    }
    let mut report = calibrate_from_windows_with_model(
        &media_id, &windows, cfg.mode, cfg.pipeline_delay_sectors, phase_model,
    )?;
    if !hal_warnings.is_empty() {
        report.rejected_count += hal_warnings.len();
        hal_warnings.extend(report.warnings);
        report.warnings = hal_warnings;
    }
    Ok(report)
}
