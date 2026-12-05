# Architecture Overview

**English** | [简体中文](../zh-CN/architecture.md)

[← Back to README](../../README.md)

## 4-Layer Workspace Design

`optical-litho` is organized as a 4-layer Rust Cargo workspace plus an external `apps/` directory, keeping hardware transport, drive drivers, core math, and user-facing frontends cleanly separated:

```text
optical-litho/
├── crates/
│   ├── litho-transport/   # Layer 1: OS SCSI transport & device command abstraction
│   ├── litho-hal/         # Layer 2: Hardware-agnostic drive traits & drive implementations
│   ├── litho-engine/      # Layer 3A: Pure math & calibration / rendering algorithms
│   └── litho-host/        # Layer 3B: Standalone headless executable (`litho-core`)
├── apps/                  # Layer 4: External-language GUIs or scripts calling `litho-core`
└── docs/                  # Bilingual user & developer documentation
```

### Layer Responsibilities

1. **`litho-transport` (Interface Layer)**
   - Provides OS-level optical drive I/O (`SptiTransport` on Windows, zero third-party FFI dependencies) and pluggable device command profiles.
   - Includes a `MockScsiTransport` so upper layers can be tested completely offline without physical hardware.
2. **`litho-hal` (Driver Layer)**
   - Exposes hardware-agnostic Rust traits (`CalibrationHal`, `OpticalScanHal`, etc.) to upper layers.
   - Encapsulates drive-specific implementations and RAII guards so temporary drive state is always restored cleanly on exit or error.
3. **`litho-engine` (Core Algorithm Layer)**
   - Pure, hardware-independent Rust algorithms: spiral geometry modeling, robust phase-locked calibration with outlier rejection and structured warnings, and DiscImageStudio preset export.
4. **`litho-host` (Host / CLI Layer)**
   - Packages Layers 1–3A into a single standalone binary (`litho-core.exe`) with clean CLI commands and JSON outputs.
5. **`apps/` (Application Layer)**
   - Any external frontend (Python, C#, Tauri, Electron, Web) simply invokes `litho-core` as a subprocess and parses its JSON output—no direct hardware or Rust dependency required.

## Running Offline Tests

All unit and mock integration tests run without a physical optical drive:

```powershell
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
```
