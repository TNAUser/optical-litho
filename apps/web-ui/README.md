# optical-litho Web UI

Lightweight, zero-dependency HTML UI for **optical-litho** (Layer 4).

## Features

- **Basic Drive & Disc Info**: Auto-detects optical drives on Windows and displays drive model, media profile, disc state, and Media ID.
- **Zero-Burn Calibration**: Runs blank DVD-R calibration (`40 × 3.0s` High Precision default or `25 × 2.0s` Fast Scan) via `litho-core.exe`.
- **On-Screen Results & JSON Export**: Displays all calibrated parameters (`innerRadiusMm`, `outerRadiusMm`, `pitchLinear`, phase RMS, inliers/warnings) directly on screen with one-click Copy JSON and Export `.json` file.

## Usage

1. Build `litho-core.exe` from the repository root:
   ```powershell
   cargo build --release --bin litho-core
   ```
2. Start the Web UI (requires Python 3, zero third-party packages):
   ```powershell
   python apps/web-ui/server.py
   ```
   Or double-click `apps/web-ui/start-ui.bat`. Your browser will automatically open `http://127.0.0.1:18090/`.
