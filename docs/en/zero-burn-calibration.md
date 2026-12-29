# Zero-Burn Calibration Guide

**English** | [简体中文](../zh-CN/zero-burn-calibration.md)

[← Back to README](../../README.md)

## What It Does

Optical disc image etching (such as [DiscImageStudio](https://github.com/JiaFeiMiao-K-Cat/DiscImageStudio)) requires knowing the exact spiral geometry of a disc—its inner radius, outer radius, and track pitch variation—down to nanometer-scale equivalence so radial lines stay straight across ~46,000 revolutions.

Traditionally, this requires burning test discs, photographing them, and manually clicking alignment points. **Zero-Burn Calibration** eliminates that loop:

- Insert a brand-new **blank DVD-R** into a supported optical drive.
- `litho-core` non-destructively reads the disc's pre-groove tracking geometry across multiple radial anchors.
- It fits a smooth spiral geometry model and exports a ready-to-use **3-parameter DiscImageStudio JSON preset** (`innerRadiusMm`, `outerRadiusMm`, `pitchLinear`).
- The disc remains **100% blank and writable** after calibration.
- Discs from the same manufacturing batch (same stamper) share virtually identical geometry—calibrate once per batch and reuse the preset for the entire spindle.

---

## Requirements

- **OS**: Windows (SPTI) or Linux (SG_IO). The account running the CLI needs access to the optical device.
- **Toolchain** (to build from source): Rust 1.85+ (Edition 2024).
- **Optical Drive**: MediaTek MT1809-based DVD writers (tested on Pioneer DVR-220L).
- **Media**: Blank DVD-R (recorded DVD-R readback mode is also supported).

---

## Building

```powershell
cargo build --release --bin litho-core
```

The standalone executable is produced at `target\release\litho-core.exe`.

---

## Linux

Build and inspect the connected drive and disc:

```sh
cargo build --release --bin litho-core
./target/release/litho-core info /dev/sr0
```

`info` opens the drive read-only and uses standard MMC commands for identity, profile, disc
status, and DVD-R media ID. The Linux calibration path opens the device read/write to configure
the drive and checks its SCSI identity before using the MT1809 driver. On Linux this path currently
accepts the Pioneer DVR-220L and the ASUS SDRW-08D2S-U (A814) described below. Linux requires `CAP_SYS_RAWIO` for
vendor-specific SCSI commands on `/dev/sr*`. Live calibration through SG_IO still needs
validation on the Pioneer.

```sh
./target/release/litho-core calibrate /dev/sr0 --export-dis disc_preset.json
```

### ASUS SDRW-08D2S-U (A814)

On Linux, the ASUS path detects blank sequential DVD-R (0x0011) or DVD-RW
(0x0014, experimental) from the MMC profile and disc status. Use the same command
for both. Recorded media, restricted-overwrite DVD-RW and DVD+RW are rejected.
Calibration does not erase, format or record the disc. The sampler uses the drive's existing spindle speed and exports the capacity reported
by the blank track. The example uses an elevated shell for vendor-specific SCSI access.

```sh
sudo ./target/release/litho-core calibrate /dev/sr0 --anchors 16 --window 4 \
  --export-dis disc_preset.json
```

For an ASUS with the [A814 snapshot firmware](../../firmware/asus-a814/README.md), use
`--sampler snapshot` to read sector and angle in one USB response. Use
`--sampler legacy` for the individual XDATA reads. Both modes use the same calibration fit.

Increase `--window` to collect more samples at each radius. Increase `--anchors` to sample
more positions across the disc. Use the same anchors and compare two scans to check repeatability
before interpreting changes in the fitted RMS.

## Windows Usage

### 1. Inspect Drive & Disc

```powershell
.\target\release\litho-core.exe info F
```

Replace `F` with your optical drive letter (accepts `F`, `F:`, or `\\.\F:`). Verify that `DiscState` reports `Blank` and `Media ID` is shown.

### 2. Run Default Zero-Burn Calibration (Recommended)

```powershell
.\target\release\litho-core.exe calibrate F --export-dis disc_preset.json
```

By default, `calibrate` runs in **blank-disc mode** with the high-precision preset:
- **40 radial anchors** (inner-radius weighted for maximum `innerRadiusMm` stability)
- **3.0 seconds** per anchor (~2.5 minutes total)
- **3-parameter** DiscImageStudio export (`innerRadiusMm`, `outerRadiusMm`, `pitchLinear`; `pitchQuadratic = 0`, `pitchCubic = 0`)

### 3. Fast Scan Preset (~1 minute)

If you want a quicker scan (~65 seconds, ~`0.3°` RMS accuracy):

```powershell
.\target\release\litho-core.exe calibrate F --anchors 25 --window 2.0 --export-dis disc_preset.json
```

### 4. Optional: Recorded-Disc Readback Mode

If you already have a recorded DVD-R of the same batch and want to verify or calibrate from it:

```powershell
.\target\release\litho-core.exe calibrate F --mode recorded --export-dis disc_preset.json
```

*(Default for `recorded` mode is `25 anchors × 1.5s`, ~45 seconds.)*

---

## CLI Options Reference

| Option | Default | Description |
| :--- | :--- | :--- |
| `--mode blank\|recorded` | `blank` | `blank`: zero-burn calibration on blank DVD-R; `recorded`: readback calibration on recorded DVD-R. |
| `--anchors N` | `40` (`blank`) / `25` (`recorded`) | Number of radial measurement anchors across the disc. |
| `--window S` | `3.0` (`blank`) / `1.5` (`recorded`) | Sampling duration per anchor in seconds (strictly uniform across all anchors). |
| `--settle S` | `0.55` (`blank`) / `0.40` (`recorded`) | Spindle settle wait after each seek in seconds. |
| `--speed KBPS` | `2770` | Target drive speed in KB/s (`2770` = 2x DVD). |
| `--lba-start HEX` | `0x004000` | Start LBA of the calibration range. |
| `--lba-end HEX` | `0x200000` | End LBA of the calibration range. |
| `--out PATH` | *(none)* | Save the full calibration report (all anchor data, residuals, warnings) as JSON. |
| `--export-dis PATH` | *(none)* | Export a DiscImageStudio-compatible geometry JSON preset. |
| `--fit-order 2\|3\|5` | `3` | Pitch polynomial order: `2` (`r0, r1`), `3` (`r0, r1, c1`, default), or `5` (`r0, r1, c1..c3`). |
| `--total-sectors N` | `2295104` | Total disc sectors used for DiscImageStudio preset export. |
| `--channel-bit-nm F` | `133.3` | Reference channel bit length (nm) used for DiscImageStudio preset export. |

---

## Using the Exported Preset in DiscImageStudio

The file written by `--export-dis` has the following standard structure:

```json
{
  "id": "optical-litho-ume02",
  "displayName": "UME02 (optical-litho Auto-Calibrated)",
  "totalSectors": 2295104,
  "innerRadiusMm": 23.9387244,
  "outerRadiusMm": 57.9525605,
  "channelBitLengthNm": 133.3,
  "pitchLinear": -0.00000244198,
  "pitchQuadratic": 0.0,
  "pitchCubic": 0.0
}
```

Import this preset directly into DiscImageStudio as a custom disc geometry profile. You can then burn your artwork directly onto the same blank disc (or any other disc from the same batch).

---

## Automatic Protection & Warnings

During calibration, `litho-core` continuously monitors data quality and automatically protects the fit from bad measurements:

| Warning Kind | Meaning & Automatic Action |
| :--- | :--- |
| `WindowDropped` | A single anchor suffered severe track loss or seek failure; skipped automatically. |
| `PartialTrackLoss` | Part of an anchor window lost tracking; trimmed to the longest continuous valid segment. |
| `LowCoherence` | An anchor had low phase coherence (`R < 0.80`); excluded automatically from the fit. |
| `OutlierRejected` | Robust IRLS fitting detected an anchor deviating by `> 12°`; weight set to `0` and excluded from final metrics. |
| `ExcessiveRpm` | Drive spun above `7500 RPM` (firmware ignored speed limit); may slightly increase noise. |
| `DegradedQuality` | Final inlier RMS exceeded `3.0°` or more than 1/3 of anchors were rejected; check disc surface and re-scan. |
