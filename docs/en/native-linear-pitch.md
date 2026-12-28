# Native linear-pitch rendering

Fit once after calibration. Pass the actual capacity in sectors, including the
region beyond the final anchor. Keep the same geometry for the full render.

```rust
use litho_engine::{LinearSpiral, render_ecc_block, DiscImageCalibrationReticle, Ecma267Tables};

let geometry = LinearSpiral::fit(&report.model, total_sectors)
    .expect("need valid calibration anchors in sector order");
let tables = Ecma267Tables::build();
let mut block = [0; 32768];
for block_index in 0..total_sectors / 16 {
    let lba = block_index * 16;
    render_ecc_block(&geometry, &DiscImageCalibrationReticle, lba, &tables, &mut block);
    // Consume this block before rendering the next one.
}
```

Only render complete blocks within the fitted capacity. Passing the original
`&report.model` keeps the constant-pitch path. Linear fitting requires at least
four ordered, distinct phase anchors. The calibration and JSON formats stay
unchanged. The library uses the same fit as the linear DiscImageStudio export,
with the native sector length for physical radius. It recovers the spindle
intercept from the unwrapped measurements. A preset JSON alone lacks that offset.

## Offline comparison

Use two or more calibration reports from the same physical disc, in the same
mode. An identical media ID alone cannot establish that they share a disc.

```sh
cargo run --release -p litho-engine --example compare -- 2297888 scan1.json scan2.json scan3.json
```

Rows identify the training scan and columns follow input order. Each entry is
RMS angular error in degrees after subtracting one mean phase offset per scan.
The summary excludes the diagonal and weights each ordered scan pair equally.
The example also checks native fit error against export error and times a
full-disc calibration reticle in memory. It alternates render order, discards
one warmup per model, and reports seven timings per model. No device I/O.

For three blank MCC 03RG20 snapshot scans (16 × 4 s, 40 × 3 s, 40 × 10 s),
the six held-out pairs scored 0.5254° constant, 0.3085° linear and 0.3255°
cubic. Linear won five pairs against cubic. Including three noisier legacy
reports gave 1.7560°, 1.6413° and 1.6425° respectively across 30 pairs.
These are repeatability measurements on one disc. They do not measure
absolute burn accuracy or validate extrapolation past the measured radii.

## Intermediate calibration model

Use `calibrate <drive> --model linear` to refine turn assignments after the
initial constant-pitch unwrap. The fit rechecks all coherent measurements until
the selected anchors and turn counts stabilize. The report stores the selected
anchors, linear phase errors and RMS. S0, K, theta0 and sector-rate residuals
still describe the constant bootstrap. For native rendering use LinearSpiral::fit
with the report model and the capacity stored in phase_model.linear.total_sectors.

The default `--model constant` preserves previous reports. Either model works
without exporting a preset. The independent `--fit-order 2|3|5` controls export
only. Order 2 uses the analytic constant model. Orders 3 and 5 fit the selected
anchors. Use the actual medium capacity for `--total-sectors` when needed.
