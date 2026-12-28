//! DiscImageStudio JSON 预设导出（支持纯净 2 参数与带 Tikhonov 正则化的 5 参数 3 次多项式）。

use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use crate::spiral::{SpiralModel, DVD_DEFAULT_TOTAL_SECTORS};

pub const DVD_CHANNEL_BITS_PER_SECTOR: f64 = 38_688.0;
pub const DIS_DEFAULT_CHANNEL_BIT_NM: f64 = 133.3;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct DiscImagePreset {
    pub id: String,
    pub display_name: String,
    pub total_sectors: u32,
    pub inner_radius_mm: f64,
    pub outer_radius_mm: f64,
    pub channel_bit_length_nm: f64,
    pub pitch_linear: f64,
    pub pitch_quadratic: f64,
    pub pitch_cubic: f64,
    #[serde(skip)]
    pub rms_deg: f64,
    #[serde(skip)]
    pub max_deg: f64,
}

/// 在给定 5 参数 `(r0, r1, c1, c2, c3)` 下精确积分 DiscImageStudio 累积圈数 `Phi(n)`。
#[allow(clippy::too_many_arguments)]
pub fn eval_discimage_phi(
    ns: &[f64],
    r0: f64,
    r1: f64,
    c1: f64,
    c2: f64,
    c3: f64,
    total_sectors: u32,
    sector_len_mm: f64,
    steps: usize,
) -> Option<Vec<f64>> {
    eval_geometry(ns, r0, r1, c1, c2, c3, total_sectors, sector_len_mm, steps, |_, phi| phi)
}

// Share the radius inversion with the native renderer without allocating radii during fitting.
#[allow(clippy::too_many_arguments)]
pub(crate) fn eval_geometry<T>(
    ns: &[f64],
    r0: f64,
    r1: f64,
    c1: f64,
    c2: f64,
    c3: f64,
    total_sectors: u32,
    sector_len_mm: f64,
    steps: usize,
    project: impl Fn(f64, f64) -> T,
) -> Option<Vec<T>> {
    let dr = r1 - r0;
    if dr <= 1.0 || r0 <= 5.0 || steps < 10 {
        return None;
    }
    // 2 参数解析快路径（零离散化误差，机器精度 1e-12 deg）
    if c1 == 0.0 && c2 == 0.0 && c3 == 0.0 {
        let p0 = PI * (r1 * r1 - r0 * r0) / ((total_sectors as f64) * sector_len_mm);
        let s0 = 2.0 * PI * r0 / sector_len_mm;
        let k = 4.0 * PI * p0 / sector_len_mm;
        return Some(
            ns.iter()
                .map(|&n| {
                    let s = (s0 * s0 + k * n).sqrt();
                    project(s * sector_len_mm / (2.0 * PI), (2.0 / k) * (s - s0))
                })
                .collect(),
        );
    }
    let dx = 1.0 / (steps as f64);
    let mut in_tab = vec![0.0f64; steps + 1];
    let mut ip_tab = vec![0.0f64; steps + 1];

    for i in 0..steps {
        let x0 = (i as f64) * dx;
        let xm = x0 + 0.5 * dx;
        let x1 = x0 + dx;

        let f0 = 1.0 + c1 * x0 + c2 * x0 * x0 + c3 * x0 * x0 * x0;
        let fm = 1.0 + c1 * xm + c2 * xm * xm + c3 * xm * xm * xm;
        let f1 = 1.0 + c1 * x1 + c2 * x1 * x1 + c3 * x1 * x1 * x1;
        if f0 <= 0.1 || fm <= 0.1 || f1 <= 0.1 {
            return None;
        }
        let rr0 = r0 + x0 * dr;
        let rrm = r0 + xm * dr;
        let rr1 = r0 + x1 * dr;

        let dn = (dx * dr / 6.0) * (2.0 * PI) * (rr0 / f0 + 4.0 * rrm / fm + rr1 / f1);
        let dp = (dx * dr / 6.0) * (1.0 / f0 + 4.0 / fm + 1.0 / f1);
        in_tab[i + 1] = in_tab[i] + dn;
        ip_tab[i + 1] = ip_tab[i] + dp;
    }

    let total_area = in_tab[steps];
    let p0 = total_area / ((total_sectors as f64) * sector_len_mm);
    if p0 <= 0.0 {
        return None;
    }
    let n_tab: Vec<f64> = in_tab.iter().map(|&a| a / (p0 * sector_len_mm)).collect();
    let phi_tab: Vec<f64> = ip_tab.iter().map(|&p| p / p0).collect();

    let mut out = Vec::with_capacity(ns.len());
    for &n in ns {
        if n <= n_tab[0] {
            out.push(project(r0, phi_tab[0]));
            continue;
        }
        if n >= n_tab[steps] {
            let slope = (phi_tab[steps] - phi_tab[steps - 1]) / (n_tab[steps] - n_tab[steps - 1]);
            out.push(project(r1, phi_tab[steps] + slope * (n - n_tab[steps])));
            continue;
        }
        let mut lo = 0usize;
        let mut hi = steps;
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if n_tab[mid] <= n {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let t = (n - n_tab[lo]) / (n_tab[hi] - n_tab[lo]);
        // 子区间精确 Simpson + 3 步牛顿迭代反求精确无量纲半径 x，彻底消除分段线性插值导致的 ±0.15° 高频锯齿
        let x0 = (lo as f64) * dx;
        let f0 = 1.0 + c1 * x0 + c2 * x0 * x0 + c3 * x0 * x0 * x0;
        let target_area = n * p0 * sector_len_mm - in_tab[lo];
        let mut x = x0 + t * dx;
        for _ in 0..3 {
            let h = x - x0;
            let xm = x0 + 0.5 * h;
            let fm = 1.0 + c1 * xm + c2 * xm * xm + c3 * xm * xm * xm;
            let fx = 1.0 + c1 * x + c2 * x * x + c3 * x * x * x;
            let rr0 = r0 + x0 * dr;
            let rrm = r0 + xm * dr;
            let rrx = r0 + x * dr;
            let area = (h * dr / 6.0) * (2.0 * PI) * (rr0 / f0 + 4.0 * rrm / fm + rrx / fx);
            let deriv = (2.0 * PI) * dr * (rrx / fx);
            x -= (area - target_area) / deriv;
        }
        let h = x - x0;
        let xm = x0 + 0.5 * h;
        let fm = 1.0 + c1 * xm + c2 * xm * xm + c3 * xm * xm * xm;
        let fx = 1.0 + c1 * x + c2 * x * x + c3 * x * x * x;
        let dp = (h * dr / 6.0) * (1.0 / f0 + 4.0 / fm + 1.0 / fx);
        out.push(project(r0 + x * dr, (ip_tab[lo] + dp) / p0));
    }
    Some(out)
}

fn solve_nxn(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Vec<f64> {
    let n = b.len();
    for col in 0..n {
        let mut piv = col;
        for r in (col + 1)..n {
            if a[r][col].abs() > a[piv][col].abs() {
                piv = r;
            }
        }
        a.swap(col, piv);
        b.swap(col, piv);
        for r in (col + 1)..n {
            let f = a[r][col] / a[col][col];
            for c in col..n {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = vec![0.0; n];
    for r in (0..n).rev() {
        let mut s = b[r];
        for (c, &xc) in x.iter().enumerate().skip(r + 1) {
            s -= a[r][c] * xc;
        }
        x[r] = s / a[r][r];
    }
    x
}

/// DiscImageStudio 导出拟合阶数。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum PitchFitOrder {
    /// 2 参数：仅拟合 `(innerRadiusMm, outerRadiusMm)`，`c1 = c2 = c3 = 0`。
    Constant,
    /// 3 参数（默认）：拟合 `(innerRadiusMm, outerRadiusMm, pitchLinear)`，`c2 = c3 = 0`。
    #[default]
    Linear,
    /// 5 参数：拟合 `(innerRadiusMm, outerRadiusMm, pitchLinear, pitchQuadratic, pitchCubic)`。
    Cubic,
}

/// 将标定好的 `SpiralModel` 导出为 DiscImageStudio JSON 预设。
/// 默认推荐使用 `PitchFitOrder::Linear`（3 参数：`r0, r1, c1`）。
pub fn export_to_discimage(
    model: &SpiralModel,
    total_sectors: u32,
    channel_bit_length_nm: f64,
    order: PitchFitOrder,
) -> DiscImagePreset {
    let total_sec = if total_sectors == 0 {
        DVD_DEFAULT_TOTAL_SECTORS
    } else {
        total_sectors
    };
    let ls = DVD_CHANNEL_BITS_PER_SECTOR * (channel_bit_length_nm * 1e-6);

    // 解析初值：S(n) = 2*pi*r(n) / ls
    let r0_init = model.s0 * ls / (2.0 * PI);
    let r1_init = model.sectors_per_rev(total_sec as f64) * ls / (2.0 * PI);

    let effective_order = match order {
        PitchFitOrder::Cubic if model.phase_anchors.len() >= 6 => PitchFitOrder::Cubic,
        PitchFitOrder::Linear if model.phase_anchors.len() >= 4 => PitchFitOrder::Linear,
        _ => PitchFitOrder::Constant,
    };

    let (ns, target_phi): (Vec<f64>, Vec<f64>) = if effective_order != PitchFitOrder::Constant {
        (
            model.phase_anchors.iter().map(|a| a.n).collect(),
            model.phase_anchors.iter().map(|a| a.phi_rev).collect(),
        )
    } else {
        let mut xs = Vec::with_capacity(40);
        let mut ys = Vec::with_capacity(40);
        for i in 0..40 {
            let n = (i as f64) / 39.0 * (total_sec as f64);
            xs.push(n);
            ys.push(model.revolutions_analytic(n));
        }
        (xs, ys)
    };

    let dim = match effective_order {
        PitchFitOrder::Constant => 2,
        PitchFitOrder::Linear => 3,
        PitchFitOrder::Cubic => 5,
    };
    let mut params = [r0_init, r1_init, 0.0, 0.0, 0.0];
    let eps = [1e-5, 1e-5, 1e-7, 1e-7, 1e-7];
    // 轻量 Tikhonov 正则化防止高阶项在边缘过拟合
    let reg = [1e-12, 1e-12, 1e-9, 1e-9, 1e-9];

    for _ in 0..12 {
        let Some(cur) = eval_discimage_phi(
            &ns, params[0], params[1], params[2], params[3], params[4], total_sec, ls, 1000,
        ) else {
            break;
        };
        let m_diff: f64 = target_phi
            .iter()
            .zip(cur.iter())
            .map(|(t, c)| t - c)
            .sum::<f64>()
            / (ns.len() as f64);
        let res: Vec<f64> = target_phi
            .iter()
            .zip(cur.iter())
            .map(|(t, c)| (t - c) - m_diff)
            .collect();

        let mut j_cols = Vec::with_capacity(dim);
        for j in 0..dim {
            let mut p2 = params;
            p2[j] += eps[j];
            let Some(ph2) = eval_discimage_phi(
                &ns, p2[0], p2[1], p2[2], p2[3], p2[4], total_sec, ls, 1000,
            ) else {
                break;
            };
            let raw_col: Vec<f64> = ph2
                .iter()
                .zip(cur.iter())
                .map(|(a, b)| (a - b) / eps[j])
                .collect();
            let mc = raw_col.iter().sum::<f64>() / (raw_col.len() as f64);
            j_cols.push(raw_col.into_iter().map(|v| v - mc).collect::<Vec<f64>>());
        }
        if j_cols.len() != dim {
            break;
        }

        let mut jtj = vec![vec![0.0; dim]; dim];
        let mut jtr = vec![0.0; dim];
        for r in 0..dim {
            jtj[r][r] += reg[r];
            for (i, &ri) in res.iter().enumerate() {
                jtr[r] += j_cols[r][i] * ri;
                for c in 0..dim {
                    jtj[r][c] += j_cols[r][i] * j_cols[c][i];
                }
            }
        }
        let step = solve_nxn(jtj, jtr);
        let max_step = step.iter().map(|v| v.abs()).fold(0.0f64, f64::max);
        for j in 0..dim {
            params[j] += step[j];
        }
        if max_step < 1e-10 {
            break;
        }
    }

    let [r0, r1, c1, c2, c3] = params;
    let (rms_deg, max_deg) = if let Some(final_phi) =
        eval_discimage_phi(&ns, r0, r1, c1, c2, c3, total_sec, ls, 1000)
    {
        let mean: f64 = target_phi
            .iter()
            .zip(final_phi.iter())
            .map(|(t, c)| t - c)
            .sum::<f64>()
            / (ns.len() as f64);
        let errs: Vec<f64> = target_phi
            .iter()
            .zip(final_phi.iter())
            .map(|(t, c)| ((t - c) - mean) * 360.0)
            .collect();
        let rms = (errs.iter().map(|e| e * e).sum::<f64>() / (errs.len() as f64)).sqrt();
        let mx = errs.iter().map(|e| e.abs()).fold(0.0f64, f64::max);
        (rms, mx)
    } else {
        (0.0, 0.0)
    };

    let slug = if model.media_id.is_empty() {
        "dvdr".to_string()
    } else {
        model.media_id.to_lowercase().replace(' ', "-")
    };
    DiscImagePreset {
        id: format!("optical-litho-{slug}"),
        display_name: format!(
            "{} (optical-litho Auto-Calibrated)",
            if model.media_id.is_empty() {
                "DVD-R"
            } else {
                &model.media_id
            }
        ),
        total_sectors: total_sec,
        inner_radius_mm: r0,
        outer_radius_mm: r1,
        channel_bit_length_nm,
        pitch_linear: c1,
        pitch_quadratic: c2,
        pitch_cubic: c3,
        rms_deg,
        max_deg,
    }
}
