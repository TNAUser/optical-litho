# optical-litho

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](./LICENSE)

**English** | [简体中文](./README.zh-CN.md)

`optical-litho` is a high-precision optical disc geometry calibration and lithography core written in Rust. It compiles to a standalone headless CLI (`litho-core`) that can be used directly or integrated by external frontends in any language.

## Overview

In the current **v0.1.0** release, the primary packaged feature is **Zero-Burn Blank Disc Calibration**:

- **Zero wasted discs**: Calibrates the spiral geometry of a brand-new **blank DVD-R** without burning a single test disc and without taking photos.
- **High accuracy out of the box**: Default `40 anchors × 3.0s` scan (~2.5 minutes) exports a **3-parameter** (`innerRadiusMm`, `outerRadiusMm`, `pitchLinear`) geometry preset natively compatible with [DiscImageStudio](https://github.com/JiaFeiMiao-K-Cat/DiscImageStudio), achieving ~`0.14°` RMS accuracy across the full disc.
- **Automatic outlier & track-loss protection**: Detects tracking glitches, low-coherence anchors, and excessive spindle speed, automatically ignoring bad anchors while emitting structured warnings.
- **Modular 4-layer architecture**: Separates transport, drive HAL, calibration engine, and CLI host so new drives and external UIs can be added cleanly.

## Quick Start

```powershell
# Build the release binary (Windows, Rust 1.85+ / Edition 2024)
cargo build --release --bin litho-core

# Check drive and inserted disc status
.\target\release\litho-core.exe info F

# Run zero-burn calibration on a blank DVD-R and export a DiscImageStudio preset
.\target\release\litho-core.exe calibrate F --export-dis my_disc_preset.json
```

### Optional: Flash MT1809 Custom Firmware (Pioneer DVR-220L / QSI DDW-243S only)

To unlock high-speed DRAM waveform calibration, 2D laser power LUTs, and LabelFlash bitstream mode, make sure the **drive tray is empty** and flash custom firmware **v2.5** from `firmware/` (do not power off during flashing):

```powershell
# Option 1: Right-click and "Run as administrator", or run from an elevated terminal (defaults to F:)
.\firmware\flash_custom_fw.bat F:

# Option 2: Verify offline and flash via Python 3 from an elevated terminal
python .\firmware\flash_mt1809_fw.py --verify-only
python .\firmware\flash_mt1809_fw.py --drive F: --flash

# Restore stock 120605 firmware at any time (Administrator required)
.\firmware\restore_stock_fw.bat F:
```

## Documentation

| Document | Description |
| :--- | :--- |
| [Zero-Burn Calibration Guide](./docs/en/zero-burn-calibration.md) | Complete guide to blank-disc calibration, CLI options, DiscImageStudio preset export, and warnings. |
| [MT1809 Custom Firmware & Flasher](./firmware/README.md) | Packaged v2.5 custom firmware, stock backup, SHA-256 checksums, and flashing/restore instructions. |
| [HTML Web UI](./apps/web-ui/README.md) | Zero-dependency browser UI for drive info inspection, zero-burn calibration, and one-click JSON export. |
| [Architecture Overview](./docs/en/architecture.md) | 4-layer workspace layout and how external applications integrate with `litho-core`. |

## License

This project is licensed under the [MIT License](./LICENSE).
