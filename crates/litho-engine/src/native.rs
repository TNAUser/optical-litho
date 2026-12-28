//! Native geometry prepared once per calibration, outside the ECC render loop.
use crate::discimage::{DVD_CHANNEL_BITS_PER_SECTOR, eval_geometry};
use crate::{PitchFitOrder, SpiralModel, export_to_discimage};
use std::f64::consts::TAU;

pub trait RenderGeometry {
    /// Radius in mm and continuous angle in radians, including spindle alignment.
    /// The angle must stay unwrapped across block boundaries.
    fn position(&self, n: f64) -> (f64, f64);
}

impl RenderGeometry for SpiralModel {
    fn position(&self, n: f64) -> (f64, f64) {
        (
            self.radius_mm(n),
            TAU * self.revolutions_analytic(n) + self.theta0_rad,
        )
    }
}

/// A linear pitch fit with a per-scan spindle offset. Keep the original model
/// for unwrapping, or for rendering if there are too few calibration anchors.
pub struct LinearSpiral {
    nodes: Vec<(f64, f64)>,
    step: f64,
    total: f64,
    sector_len: f64,
    offset: f64,
}

impl LinearSpiral {
    /// Use the actual medium capacity. Native radius units follow the calibration's
    /// sector length, which can differ from DiscImageStudio's channel-bit default.
    pub fn fit(model: &SpiralModel, total_sectors: u32) -> Option<Self> {
        let anchors = &model.phase_anchors;
        let total = f64::from(total_sectors);
        let len = model.sector_len_mm;
        if anchors.len() < 4
            || anchors.windows(2).any(|w| w[0].n >= w[1].n)
            || total_sectors == 0
            || !len.is_finite()
            || len <= 0.0
            || !model.s0.is_finite()
            || !model.k.is_finite()
            || model.s0 <= 0.0
            || model.k <= 0.0
            || anchors
                .iter()
                .any(|a| !(0.0..=total).contains(&a.n) || !a.phi_rev.is_finite())
        {
            return None;
        }
        let preset = export_to_discimage(
            model,
            total_sectors,
            len * 1e6 / DVD_CHANNEL_BITS_PER_SECTOR,
            PitchFitOrder::Linear,
        );
        if !preset.rms_deg.is_finite() {
            return None;
        }
        // One node per ~256 sectors. Add the anchors to the same integration
        // pass to recover the phase intercept removed by the export fit.
        let count = total_sectors.div_ceil(256) as usize;
        let step = total / count as f64;
        let ns: Vec<_> = (0..=count)
            .map(|i| i as f64 * step)
            .chain(anchors.iter().map(|a| a.n))
            .collect();
        let mut nodes = eval_geometry(
            &ns,
            preset.inner_radius_mm,
            preset.outer_radius_mm,
            preset.pitch_linear,
            0.,
            0.,
            total_sectors,
            len,
            1000,
            |r, phi| (r, TAU * phi),
        )?;
        let offset = nodes
            .drain(count + 1..)
            .zip(anchors)
            .map(|((_, theta), a)| TAU * a.phi_rev - theta)
            .sum::<f64>()
            / anchors.len() as f64;
        if !offset.is_finite() || !nodes.windows(2).all(|w| w[0].0 < w[1].0 && w[0].1 < w[1].1) {
            return None;
        }
        Some(Self {
            nodes,
            step,
            total,
            sector_len: len,
            offset,
        })
    }
}

impl RenderGeometry for LinearSpiral {
    fn position(&self, n: f64) -> (f64, f64) {
        assert!(
            (0.0..=self.total).contains(&n),
            "sector outside fitted medium"
        );
        let u = n / self.step;
        let i = (u as usize).min(self.nodes.len() - 2);
        let t = u - i as f64;
        let (r0, a) = self.nodes[i];
        let (r1, b) = self.nodes[i + 1];
        // Cubic Hermite interpolation of angle, using d(theta)/dn = sector length / radius.
        // This is interpolation of the linear pitch fit, not a cubic pitch model.
        let d = b - a;
        let m = self.step * self.sector_len;
        let correction = (1. - t) * (m / r0 - d) + t * (d - m / r1);
        (
            r0 + t * (r1 - r0),
            self.offset + a + t * d + t * (1. - t) * correction,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DVD_DEFAULT_TOTAL_SECTORS, PhaseAnchor};
    #[test]
    fn rejects_missing_or_degenerate_anchors() {
        let mut m = SpiralModel::nominal_dvdr();
        assert!(LinearSpiral::fit(&m, DVD_DEFAULT_TOTAL_SECTORS).is_none());
        m.phase_anchors = vec![
            PhaseAnchor {
                n: 100.,
                phi_rev: 3.
            };
            4
        ];
        assert!(LinearSpiral::fit(&m, DVD_DEFAULT_TOTAL_SECTORS).is_none());
    }

    #[test]
    fn linear_geometry_tracks_direct_integration_including_spindle_zero() {
        let total = 2_297_888;
        let mut m = SpiralModel::nominal_dvdr();
        let ns: Vec<_> = (0..40).map(|i| 16000. + (i as f64) * 53000.).collect();
        let direct = |n: &[f64]| {
            eval_geometry(
                n,
                24.,
                58.,
                -1e-5,
                0.,
                0.,
                total,
                m.sector_len_mm,
                2000,
                |r, phi| (r, phi + 0.83),
            )
            .unwrap()
        };
        m.phase_anchors = direct(&ns)
            .into_iter()
            .zip(ns)
            .map(|((_, phi_rev), n)| PhaseAnchor { n, phi_rev })
            .collect();
        let fit = LinearSpiral::fit(&m, total).unwrap();
        let sectors: Vec<_> = (0..=total).step_by(16).map(f64::from).collect();
        for ((radius, rev), n) in direct(&sectors).into_iter().zip(sectors) {
            let (r, theta) = fit.position(n);
            assert!((r - radius).abs() < 1e-5);
            assert!((theta - TAU * rev).to_degrees().abs() < 0.0001);
        }
    }
}
