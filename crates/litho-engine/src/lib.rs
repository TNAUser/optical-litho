//! [3A. 基础应用层] 硬件无关的核心物理算法与业务编排。
//!
//! 已固化经真机实测验证的黄金核心：
//! - `spiral`    : DVD-R 阿基米德螺旋解析模型 + 非均匀抗混叠锚点生成
//! - `calibrate` : 双模式相位锁相标定（空白盘免刻录 `~0.48° RMS` / 已刻盘逐扇区 `~0.27° RMS`）
//! - `discimage` : DiscImageStudio 2 参数 & 正则化 5 参数 3 次多项式导出
//! - `ecma267`   : ECMA-267 15-bit LFSR 预加扰与 32 KB ECC 块实时极坐标渲染器

pub mod calibrate;
pub mod discimage;
pub mod dram_sampler;
pub mod ecma267;
pub mod spiral;
mod native;
pub use native::{LinearSpiral, RenderGeometry};

pub use calibrate::{
    PhaseModel, calibrate_disc_with_model, calibrate_from_windows_with_model,
    analyze_radius_window, calibrate_disc, calibrate_from_windows, fit_phase_locked,
    fit_spiral_coarse, CalibrationConfig, CalibrationError, CalibrationMode, CalibrationReport,
    CalibrationWarning, RadiusMeasurement, WarningKind, DEFAULT_LPP_DELAY_SECTORS,
    DEFAULT_RECORDED_DELAY_SECTORS,
};
pub use discimage::{
    eval_discimage_phi, export_to_discimage, DiscImagePreset, PitchFitOrder,
    DIS_DEFAULT_CHANNEL_BIT_NM,
};
pub use dram_sampler::{
    compute_delay_ticks, dram_samples_to_tracking, DramCalibrationSampler, DRAM_CALIB_SAMPLE_COUNT,
};
pub use ecma267::{
    render_ecc_block, DiscImageCalibrationReticle, Ecma267Tables, PolarPattern, BRIGHT_EFM_BYTE,
    DARK_EFM_BYTE,
};
pub use spiral::{
    generate_anchor_lbas, PhaseAnchor, SpiralModel, DVD_DATA_START_PSN, DVD_DEFAULT_TOTAL_SECTORS,
};

#[cfg(test)]
mod tests {
    use super::*;
    use litho_hal::TrackingSample;

    #[test]
    fn spiral_roundtrip_and_anchors() {
        let nom = SpiralModel::nominal_dvdr();
        let n = 1_234_567.0;
        let r = nom.radius_mm(n);
        assert!((nom.n_from_radius_mm(r) - n).abs() < 1e-6);

        let lbas = generate_anchor_lbas(25, 0x004000, 0x200000);
        assert!(lbas.len() >= 20);
        assert!(lbas.windows(2).all(|w| w[1] > w[0]));
        assert!(lbas.iter().all(|&l| l.is_multiple_of(0x10)));
    }

    #[test]
    fn recorded_mode_recovers_exact_spiral_even_with_outlier_and_fg_bias() {
        // 真实 MCC 03RG20 级参数
        let gt = SpiralModel {
            s0: 29.230125,
            k: 1.7986258e-3,
            theta0_rad: 1.2345,
            media_id: "MCC 03RG20".to_string(),
            ..SpiralModel::nominal_dvdr()
        };
        let lbas = generate_anchor_lbas(25, 0x004000, 0x220000);
        let true_rpm = 3600.0;
        let fg_biased_rpm = true_rpm * 1.001; // 模拟真实光驱 +1000 ppm FG 偏差

        let mut windows = Vec::new();
        for (idx, &lba) in lbas.iter().enumerate() {
            let mut raw = Vec::new();
            let phi_start = gt.revolutions_analytic(lba as f64);
            // 故意在第 3 个锚点模拟严重硬件脱轨（全 0 无效 PSN）
            if idx == 3 {
                windows.push((lba, vec![TrackingSample { timestamp_s: 0.0, psn: 0, rpm: 0.0, angle_frac: -1.0 }; 20]));
                continue;
            }
            // 2.0 s 窗口，每 2 ms 采样一次（800 点）
            for step in 0..800 {
                let t = (step as f64) * 0.0025;
                let rev = phi_start + t * (true_rpm / 60.0);
                // 反算物理精确 n(rev): sqrt(S0^2 + K*n) = S0 + 0.5*K*rev
                let s = gt.s0 + 0.5 * gt.k * rev;
                let n_true = (s * s - gt.s0 * gt.s0) / gt.k;
                // 真实逐扇区计数 psn = floor(n_true) + 0x030000，其统计均值精确落后物理位置 0.50 扇区
                let psn = (n_true.floor() as u32) + DVD_DATA_START_PSN;
                let mut angle_frac = (rev + gt.theta0_rad / (2.0 * std::f64::consts::PI)).rem_euclid(1.0);
                // 故意在第 7 个锚点注入 +35° 严重离群毛刺，验证 Huber IRLS 抗干扰能力
                if idx == 7 {
                    angle_frac = (angle_frac + 35.0 / 360.0).rem_euclid(1.0);
                }
                raw.push(TrackingSample {
                    timestamp_s: t,
                    psn,
                    rpm: fg_biased_rpm,
                    angle_frac,
                });
            }
            windows.push((lba, raw));
        }

        let report = calibrate_from_windows(
            "MCC 03RG20",
            &windows,
            CalibrationMode::RecordedSector,
            DEFAULT_RECORDED_DELAY_SECTORS,
        )
        .expect("calibration should succeed");

        let total_revs_gt = gt.revolutions_analytic(2_297_888.0);
        let total_revs_fit = report.model.revolutions_analytic(2_297_888.0);
        let err_deg = (total_revs_fit - total_revs_gt).abs() * 360.0;
        assert!(
            err_deg < 0.25,
            "Expected < 0.25 deg total rev error across 46,000 revs despite +1000ppm FG bias, track-loss & 35-deg outlier, got {err_deg:.4} deg"
        );
        assert_eq!(report.rejected_count, 2);
        assert!(report.warnings.iter().any(|w| w.kind == WarningKind::WindowDropped && w.lba == Some(lbas[3])));
        assert!(report.warnings.iter().any(|w| w.kind == WarningKind::OutlierRejected && w.lba == Some(lbas[7])));
        assert!(report.phase_rms_deg < 0.5, "Inlier RMS should exclude rejected outliers, got {}", report.phase_rms_deg);

        let linear = calibrate_from_windows_with_model(
            "MCC 03RG20",
            &windows,
            CalibrationMode::RecordedSector,
            DEFAULT_RECORDED_DELAY_SECTORS,
            PhaseModel::Linear { total_sectors: 2_297_888 },
        ).unwrap();
        assert_eq!(linear.rejected_count, 2);
        let preset = export_to_discimage(
            &linear.model, 2_297_888, DIS_DEFAULT_CHANNEL_BIT_NM, PitchFitOrder::Linear,
        );
        assert!((linear.phase_rms_deg - preset.rms_deg).abs() < 0.0001);
        assert_eq!(report.phase_model, PhaseModel::Constant);
        assert!(serde_json::to_value(&report).unwrap().get("phase_model").is_none());
        let json = serde_json::to_string(&linear).unwrap();
        let restored: CalibrationReport = serde_json::from_str(&json).unwrap();
        assert_eq!(restored.phase_model, linear.phase_model);

        // A missing anchor must be reconsidered, while the 35-degree error stays rejected.
        let mut refined = report.model.clone();
        refined.phase_anchors.remove(1);
        let res = calibrate::refine_linear_phase(&mut refined, &report.measurements, 2_297_888).unwrap();
        assert_eq!(refined.phase_anchors.len(), report.inlier_count);
        assert!(res.iter().flatten().any(|e| e.abs() > 30.0));
        assert!(calibrate::refine_linear_phase(&mut refined, &report.measurements, 100).is_err());

        let preset3 = export_to_discimage(
            &report.model,
            2_297_888,
            DIS_DEFAULT_CHANNEL_BIT_NM,
            PitchFitOrder::default(),
        );
        assert_eq!(preset3.pitch_quadratic, 0.0);
        assert_eq!(preset3.pitch_cubic, 0.0);
        assert!(preset3.rms_deg < 0.25, "DIS default 3-param export RMS too high: {}", preset3.rms_deg);
    }

    #[test]
    fn ecma267_tables_and_render_smoke() {
        let tbl = Ecma267Tables::build();
        // 亮/暗查找表同字节异或应恒等于 BRIGHT ^ DARK = 0x9B
        for seed in 0..16 {
            for b in 0..2048 {
                assert_eq!(tbl.bright[seed][b] ^ tbl.dark[seed][b], BRIGHT_EFM_BYTE ^ DARK_EFM_BYTE);
            }
        }
        let nom = SpiralModel::nominal_dvdr();
        let mut buf = [0u8; 32_768];
        render_ecc_block(&nom, &DiscImageCalibrationReticle, 0x050000, &tbl, &mut buf);
        assert!(buf.iter().any(|&v| v != 0));
    }
}
