//! [3B. 对接层] 独立可执行文件 `litho-core`（CLI + JSON 宿主）。
//!
//! 职责：
//! - 将第 1 层 (`litho-transport`)、第 2 层 (`litho-hal`) 与第 3A 层 (`litho-engine`) 封装为统一命令行工具
//! - 供 `apps/` 下的 Python / C# / Web / Tauri 等任意上层应用调用

use std::env;
use std::fs;
use std::process::ExitCode;

use litho_engine::{
    calibrate_disc, export_to_discimage, CalibrationConfig, CalibrationMode, PitchFitOrder,
    DIS_DEFAULT_CHANNEL_BIT_NM, DVD_DEFAULT_TOTAL_SECTORS,
};
use litho_hal::{Mt1809Drive, OpticalScanHal, SampleMode};

const VERSION: &str = env!("CARGO_PKG_VERSION");

fn print_usage() {
    eprintln!("litho-core {VERSION} - optical-litho headless CLI");
    eprintln!();
    eprintln!("Usage:");
    eprintln!("  litho-core info <drive>");
    eprintln!("  litho-core calibrate <drive> [options]");
    eprintln!("  litho-core --version | --help");
    eprintln!();
    eprintln!("Calibrate Options:");
    eprintln!("  --mode blank|recorded      Calibration mode (default: blank)");
    eprintln!("  --anchors N                Number of radial anchors (default: 40 blank / 25 recorded)");
    eprintln!("  --window S                 Sampling duration per anchor in seconds (default: 3.0 blank / 1.5 recorded)");
    eprintln!("  --settle S                 Spindle settle delay after seek in seconds (default: 0.55 blank / 0.40 recorded)");
    eprintln!("  --speed KBPS               Target drive read speed in KB/s (default: 2770 = 2x DVD)");
    eprintln!("  --lba-start HEX            Start LBA for calibration range (default: 0x004000)");
    eprintln!("  --lba-end HEX              End LBA for calibration range (default: 0x200000)");
    eprintln!("  --out PATH                 Save full JSON calibration report to PATH");
    eprintln!("  --export-dis PATH          Export DiscImageStudio JSON preset to PATH");
    eprintln!("  --fit-order 2|3|5          DiscImageStudio pitch model order (default: 3)");
    eprintln!("  --total-sectors N          Total disc sectors for preset export (default: 2295104)");
    eprintln!("  --channel-bit-nm F         Channel bit length in nm for preset export (default: 133.3)");
}

fn parse_u32_auto(s: &str) -> Result<u32, String> {
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u32::from_str_radix(hex, 16).map_err(|e| format!("invalid hex '{s}': {e}"))
    } else {
        s.parse::<u32>().map_err(|e| format!("invalid int '{s}': {e}"))
    }
}

fn cmd_info(drive_arg: &str) -> Result<(), String> {
    let mut drv = Mt1809Drive::open_spti(drive_arg).map_err(|e| e.to_string())?;
    let info = drv.get_drive_info().map_err(|e| e.to_string())?;
    println!("Drive     : {} {} (Rev {})", info.vendor, info.product, info.revision);
    println!("Profile   : {} (0x{:04X})", info.profile_name, info.profile_id);
    println!(
        "DiscState : 0x{:02X} ({})",
        info.disc_status,
        if info.is_blank() { "Blank" } else { "Recorded/Closed" }
    );
    println!(
        "Media ID  : {}",
        if info.media_id.is_empty() { "N/A" } else { &info.media_id }
    );
    if let Ok(desc) = drv.read_disc_descriptor() {
        println!(
            "DiscDesc  : disc_idx=0x{:02X} speed_class={} cached=0x{:02X} max_x={} desc={:02X?}",
            desc.disc_idx, desc.speed_class, desc.cached_disc_idx, desc.max_speed_x, desc.descriptor
        );
    }
    if let Ok(sbad) = drv.read_sbad_dc() {
        println!("SBAD DC   : 0x{sbad:04X} ({sbad})");
    }
    if let Ok(rf) = drv.read_rf_envelope() {
        println!(
            "RF Env    : valid={} TOP={} CENTER={} BOTTOM={} PP={} Beta={:+.4}",
            rf.valid, rf.rf_top, rf.rf_center, rf.rf_bottom, rf.rf_pp, rf.beta
        );
    }
    Ok(())
}

fn cmd_calibrate(drive_arg: &str, args: &[String]) -> Result<(), String> {
    let mut mode = CalibrationMode::BlankLpp;
    let mut anchors: Option<usize> = None;
    let mut window_s: Option<f64> = None;
    let mut settle_s: Option<f64> = None;
    let mut speed_kbps: Option<u16> = None;
    let mut lba_start: Option<u32> = None;
    let mut lba_end: Option<u32> = None;
    let mut out_path: Option<String> = None;
    let mut export_dis_path: Option<String> = None;
    let mut fit_order = PitchFitOrder::Linear; // 默认 3 参数 (r0, r1, c1)
    let mut total_sectors: u32 = DVD_DEFAULT_TOTAL_SECTORS;
    let mut channel_bit_nm: f64 = DIS_DEFAULT_CHANNEL_BIT_NM;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--mode" => {
                i += 1;
                let v = args.get(i).ok_or("--mode requires a value")?;
                mode = match v.as_str() {
                    "blank" => CalibrationMode::BlankLpp,
                    "recorded" => CalibrationMode::RecordedSector,
                    other => return Err(format!("unknown mode '{other}' (use blank|recorded)")),
                };
            }
            "--anchors" => {
                i += 1;
                anchors = Some(
                    args.get(i)
                        .ok_or("--anchors requires a value")?
                        .parse::<usize>()
                        .map_err(|e| format!("invalid --anchors: {e}"))?,
                );
            }
            "--window" => {
                i += 1;
                window_s = Some(
                    args.get(i)
                        .ok_or("--window requires a value")?
                        .parse::<f64>()
                        .map_err(|e| format!("invalid --window: {e}"))?,
                );
            }
            "--settle" => {
                i += 1;
                settle_s = Some(
                    args.get(i)
                        .ok_or("--settle requires a value")?
                        .parse::<f64>()
                        .map_err(|e| format!("invalid --settle: {e}"))?,
                );
            }
            "--speed" => {
                i += 1;
                speed_kbps = Some(
                    args.get(i)
                        .ok_or("--speed requires a value")?
                        .parse::<u16>()
                        .map_err(|e| format!("invalid --speed: {e}"))?,
                );
            }
            "--lba-start" => {
                i += 1;
                lba_start = Some(parse_u32_auto(
                    args.get(i).ok_or("--lba-start requires a value")?,
                )?);
            }
            "--lba-end" => {
                i += 1;
                lba_end = Some(parse_u32_auto(
                    args.get(i).ok_or("--lba-end requires a value")?,
                )?);
            }
            "--out" => {
                i += 1;
                out_path = Some(args.get(i).ok_or("--out requires a value")?.clone());
            }
            "--export-dis" => {
                i += 1;
                export_dis_path = Some(args.get(i).ok_or("--export-dis requires a value")?.clone());
            }
            "--fit-order" => {
                i += 1;
                let v = args.get(i).ok_or("--fit-order requires 2, 3, or 5")?;
                fit_order = match v.as_str() {
                    "2" => PitchFitOrder::Constant,
                    "3" => PitchFitOrder::Linear,
                    "5" => PitchFitOrder::Cubic,
                    other => return Err(format!("invalid --fit-order '{other}' (use 2, 3, or 5)")),
                };
            }
            "--total-sectors" => {
                i += 1;
                total_sectors = parse_u32_auto(
                    args.get(i).ok_or("--total-sectors requires a value")?,
                )?;
            }
            "--channel-bit-nm" => {
                i += 1;
                channel_bit_nm = args
                    .get(i)
                    .ok_or("--channel-bit-nm requires a value")?
                    .parse::<f64>()
                    .map_err(|e| format!("invalid --channel-bit-nm: {e}"))?;
            }
            other => return Err(format!("unknown option '{other}'")),
        }
        i += 1;
    }

    let mut cfg = match mode {
        CalibrationMode::BlankLpp => CalibrationConfig::blank_dvdr_default(),
        CalibrationMode::RecordedSector => CalibrationConfig::recorded_dvdr_default(),
    };
    if let Some(a) = anchors {
        cfg.anchor_count = a;
    }
    if let Some(w) = window_s {
        cfg.window_s = w;
    }
    if let Some(s) = settle_s {
        cfg.settle_s = s;
    }
    if let Some(sp) = speed_kbps {
        cfg.speed_kbps = sp;
    }
    if let Some(start) = lba_start {
        cfg.lba_start = start;
    }
    if let Some(end) = lba_end {
        cfg.lba_end = end;
    }

    let mut drv = Mt1809Drive::open_spti(drive_arg).map_err(|e| e.to_string())?;
    let info = drv.get_drive_info().map_err(|e| e.to_string())?;
    match mode {
        CalibrationMode::BlankLpp => drv.set_sample_mode(SampleMode::BlankFast3Byte),
        CalibrationMode::RecordedSector => drv.set_sample_mode(SampleMode::Full24BitLpp),
    }

    println!(
        "Calibrating {} {} | MID={} | Mode={:?} | Anchors={} | Window={:.2}s | Settle={:.2}s | LBA=0x{:06X}..0x{:06X}",
        info.vendor,
        info.product,
        if info.media_id.is_empty() { "N/A" } else { &info.media_id },
        cfg.mode,
        cfg.anchor_count,
        cfg.window_s,
        cfg.settle_s,
        cfg.lba_start,
        cfg.lba_end,
    );

    let report = calibrate_disc(&mut drv, &cfg).map_err(|e| e.to_string())?;

    for m in &report.measurements {
        let tag = if m.is_outlier { " [OUTLIER-IGNORED]" } else { "" };
        println!(
            "  LBA=0x{:06X} | n={:9.0} | {:4.2}s ({:5.1} rev @ {:6.1} RPM) | S={:8.4} | \
             theta={:6.2} deg (R={:.2}) | res={:+6.2} deg{}",
            m.target_lba,
            m.n_mid,
            m.duration_s,
            m.revolutions,
            m.avg_rpm,
            m.sectors_per_rev,
            m.theta_deg,
            m.coherence_r,
            m.phase_residual_deg,
            tag
        );
    }

    println!("\n=== litho-core Calibration Result ===");
    println!(
        "  S0      = {:.8} sec/rev  (est. r0    = {:.6} mm)",
        report.model.s0,
        report.model.r0_mm()
    );
    println!(
        "  K       = {:.10e} sec/rev^2 (est. pitch = {:.6} um)",
        report.model.k,
        report.model.pitch_um()
    );
    println!(
        "  Inliers = {} | Rejected = {} | Phase RMS = {:.3} deg",
        report.inlier_count, report.rejected_count, report.phase_rms_deg
    );

    if !report.warnings.is_empty() {
        println!("\n=== Calibration Warnings ({}) ===", report.warnings.len());
        for w in &report.warnings {
            println!("  [{:?}] {}", w.kind, w.message);
        }
    }

    if let Some(path) = out_path {
        let json = serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?;
        fs::write(&path, json).map_err(|e| format!("write {path}: {e}"))?;
        println!("Saved full report JSON -> {path}");
    }

    if let Some(path) = export_dis_path {
        let preset = export_to_discimage(&report.model, total_sectors, channel_bit_nm, fit_order);
        let json = serde_json::to_string_pretty(&preset).map_err(|e| e.to_string())?;
        fs::write(&path, json).map_err(|e| format!("write {path}: {e}"))?;
        println!(
            "Exported {:?} DiscImageStudio preset -> {path} (r0={:.7}, r1={:.7}, c1={:.5e}, c2={:.5e}, c3={:.5e}, RMS={:.4} deg)",
            fit_order,
            preset.inner_radius_mm,
            preset.outer_radius_mm,
            preset.pitch_linear,
            preset.pitch_quadratic,
            preset.pitch_cubic,
            preset.rms_deg
        );
    }

    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 {
        print_usage();
        return ExitCode::FAILURE;
    }

    match args[1].as_str() {
        "-h" | "--help" => {
            print_usage();
            return ExitCode::SUCCESS;
        }
        "-V" | "--version" => {
            println!("litho-core {VERSION}");
            return ExitCode::SUCCESS;
        }
        _ => {}
    }

    if args.len() < 3 {
        print_usage();
        return ExitCode::FAILURE;
    }

    let res = match args[1].as_str() {
        "info" => cmd_info(&args[2]),
        "calibrate" => cmd_calibrate(&args[2], &args[3..]),
        _ => {
            print_usage();
            Err(format!("unknown subcommand '{}'", args[1]))
        }
    };

    match res {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("Error: {e}");
            ExitCode::FAILURE
        }
    }
}
