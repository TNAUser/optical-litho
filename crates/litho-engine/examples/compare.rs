//! Offline angular validation and full-disc ECC render benchmark.
use litho_engine::*;
use std::{f64::consts::TAU, hint::black_box, time::Instant};

fn render(model: &impl RenderGeometry, tables: &Ecma267Tables, total: u32) -> f64 {
    let mut buf = [0; 32768];
    let start = Instant::now();
    for block in 0..total / 16 {
        render_ecc_block(
            model,
            &DiscImageCalibrationReticle,
            block * 16,
            tables,
            &mut buf,
        );
        black_box(&buf);
    }
    start.elapsed().as_secs_f64() * 1000.
}

fn main() {
    let mut args = std::env::args().skip(1);
    let total: u32 = args
        .next()
        .expect("compare TOTAL_SECTORS REPORT.json ...")
        .parse()
        .unwrap();
    let reports: Vec<CalibrationReport> = args
        .map(|path| serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap())
        .collect();
    assert!(reports.len() >= 2, "provide at least two scans of one disc");
    let mut held = [0.; 3];
    for (i, r) in reports.iter().enumerate() {
        let m = &r.model;
        let native = LinearSpiral::fit(m, total).unwrap();
        for (k, order) in [
            PitchFitOrder::Constant,
            PitchFitOrder::Linear,
            PitchFitOrder::Cubic,
        ]
        .into_iter()
        .enumerate()
        {
            let p = export_to_discimage(m, total, DIS_DEFAULT_CHANNEL_BIT_NM, order);
            print!("train {i} {order:?}");
            for (j, t) in reports.iter().enumerate() {
                assert_eq!(r.media_id, t.media_id);
                let anchors = &t.model.phase_anchors;
                let ns: Vec<_> = anchors.iter().map(|a| a.n).collect();
                let pred = eval_discimage_phi(
                    &ns,
                    p.inner_radius_mm,
                    p.outer_radius_mm,
                    p.pitch_linear,
                    p.pitch_quadratic,
                    p.pitch_cubic,
                    total,
                    discimage::DVD_CHANNEL_BITS_PER_SECTOR * p.channel_bit_length_nm * 1e-6,
                    1000,
                )
                .unwrap();
                // Each scan has its own arbitrary spindle zero. Align only that intercept.
                let errors: Vec<_> = anchors
                    .iter()
                    .zip(pred)
                    .map(|(a, v)| (a.phi_rev - v) * 360.)
                    .collect();
                let mean = errors.iter().sum::<f64>() / errors.len() as f64;
                let mse =
                    errors.iter().map(|e| (e - mean).powi(2)).sum::<f64>() / errors.len() as f64;
                if i != j {
                    held[k] += mse;
                }
                if order == PitchFitOrder::Linear && i == j {
                    let actual = anchors
                        .iter()
                        .map(|a| ((a.phi_rev - native.position(a.n).1 / TAU) * 360.).powi(2))
                        .sum::<f64>()
                        / anchors.len() as f64;
                    assert!((actual.sqrt() - mse.sqrt()).abs() < 0.0001);
                }
                print!(" {:.5}", mse.sqrt());
            }
            println!();
        }
    }
    let pairs = reports.len() * (reports.len() - 1);
    println!(
        "Held-out RMS (equal scan pairs, degrees), constant / linear / cubic {:?}",
        held.map(|x| (x / pairs as f64).sqrt())
    );
    let m = &reports[0].model;
    let tables = Ecma267Tables::build();
    let start = Instant::now();
    let fit = LinearSpiral::fit(m, total).unwrap();
    println!(
        "Preparation {:.3} ms",
        start.elapsed().as_secs_f64() * 1000.
    );
    let mut a = vec![];
    let mut b = vec![];
    for i in 0..8 {
        if i % 2 == 0 {
            a.push(render(m, &tables, total));
            b.push(render(&fit, &tables, total));
        } else {
            b.push(render(&fit, &tables, total));
            a.push(render(m, &tables, total));
        }
    }
    for (name, mut times) in [("constant", a), ("linear", b)] {
        times.remove(0);
        times.sort_by(f64::total_cmp);
        println!(
            "{name} median {:.2} ms, range {:.2}..{:.2}",
            times[3], times[0], times[6]
        );
    }
}
