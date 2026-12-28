//! [3B. 对接层] 独立可执行文件 `litho-core`（CLI + JSON 宿主）。
//!
//! 职责：
//! - 将第 1 层 (`litho-transport`)、第 2 层 (`litho-hal`) 与第 3A 层 (`litho-engine`) 封装为统一命令行工具
//! - 供 `apps/` 下的 Python / C# / Web / Tauri 等任意上层应用调用

use std::env;
use std::fs;
use std::process::ExitCode;

use litho_engine::{
    calibrate_disc, export_to_discimage, CalibrationConfig, CalibrationMode,
    DramCalibrationSampler, PitchFitOrder, DIS_DEFAULT_CHANNEL_BIT_NM, DVD_DEFAULT_TOTAL_SECTORS,
};
use litho_hal::{Mt1809Drive, SampleMode, mmc};
#[cfg(windows)]
use litho_hal::OpticalScanHal;
#[cfg(target_os = "linux")]
use litho_hal::InquiryInfo;
#[cfg(target_os = "linux")]
use litho_transport::{DebugCdbProfile, SgIoTransport};

#[cfg(windows)]
type PlatformTransport = litho_transport::SptiTransport;
#[cfg(target_os = "linux")]
type PlatformTransport = SgIoTransport;

const VERSION: &str = env!("CARGO_PKG_VERSION");

fn print_usage() {
    eprintln!("litho-core {VERSION} - optical-litho headless CLI");
    eprintln!();
    eprintln!("Usage:");
    eprintln!("  litho-core info <drive>");
    eprintln!("  litho-core calibrate <drive> [options]");
    eprintln!("  litho-core --version | --help");
    #[cfg(target_os = "linux")]
    eprintln!("  <drive> is an optical device path, e.g. /dev/sr0");
    eprintln!();
    eprintln!("Calibrate Options:");
    eprintln!("  --mode blank|recorded      Calibration mode (default: blank)");
    eprintln!("  --sampler auto|dram|legacy|snapshot Sampling backend (default: auto; dram requires custom firmware)");
    eprintln!("  --anchors N                Number of radial anchors (default: 40 blank / 25 recorded)");
    eprintln!("  --window S                 Sampling duration per anchor in seconds (default: 0.8 dram / 3.0 legacy blank)");
    eprintln!("  --settle S                 Spindle settle delay after seek in seconds (default: 0.55 blank / 0.40 recorded)");
    eprintln!("  --speed KBPS               Target drive read speed in KB/s (default: 2770 = 2x DVD)");
    eprintln!("  --lba-start HEX            Start LBA for calibration range (default: 0x004000)");
    eprintln!("  --lba-end HEX              End LBA for calibration range (default: 0x200000)");
    eprintln!("  --out PATH                 Save full JSON calibration report to PATH");
    eprintln!("  --export-dis PATH          Export DiscImageStudio JSON preset to PATH");
    eprintln!("  --fit-order 2|3|5          DiscImageStudio pitch model order (default: 3)");
    eprintln!("  --total-sectors N          Total disc sectors for preset export (default: detected on ASUS A814, otherwise 2295104)");
    eprintln!("  --channel-bit-nm F         Channel bit length in nm for preset export (default: 133.3)");
}

fn parse_u32_auto(s: &str) -> Result<u32, String> {
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u32::from_str_radix(hex, 16).map_err(|e| format!("invalid hex '{s}': {e}"))
    } else {
        s.parse::<u32>().map_err(|e| format!("invalid int '{s}': {e}"))
    }
}

#[cfg(windows)]
fn cmd_info(drive_arg: &str) -> Result<(), String> {
    let mut drv = Mt1809Drive::open_spti(drive_arg).map_err(|e| e.to_string())?;
    let info = drv.get_drive_info().map_err(|e| e.to_string())?;
    let custom_fw = drv.has_custom_firmware();
    println!("Drive     : {} {} (Rev {})", info.vendor, info.product, info.revision);
    println!(
        "Firmware  : {}",
        if custom_fw {
            "Custom (DRAM Recorder)"
        } else {
            "Stock"
        }
    );
    print_media_info(&info);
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

#[cfg(target_os = "linux")]
fn cmd_info(drive_arg: &str) -> Result<(), String> {
    let mut transport = SgIoTransport::open(drive_arg, false).map_err(|e| e.to_string())?;
    let info = mmc::get_drive_info(&mut transport).map_err(|e| e.to_string())?;
    println!("Drive     : {} {} (Rev {})", info.vendor, info.product, info.revision);
    print_media_info(&info);
    Ok(())
}

fn print_media_info(info: &litho_hal::DriveInfo) {
    println!("Profile   : {} (0x{:04X})", info.profile_name, info.profile_id);
    let state_label = if info.profile_id == 0x0000 {
        "No Disc"
    } else if info.disc_status == 0xFF {
        "Unknown"
    } else if info.is_blank() {
        "Blank"
    } else {
        "Recorded/Closed"
    };
    println!("DiscState : 0x{:02X} ({state_label})", info.disc_status);
    println!(
        "Media ID  : {}",
        if info.media_id.is_empty() { "N/A" } else { &info.media_id }
    );
}

#[cfg(windows)]
fn open_calibration_drive(drive: &str) -> Result<Mt1809Drive<PlatformTransport>, String> {
    Mt1809Drive::open_spti(drive).map_err(|e| e.to_string())
}

#[cfg(target_os = "linux")]
fn open_calibration_drive(drive: &str) -> Result<Mt1809Drive<PlatformTransport>, String> {
    let mut transport = SgIoTransport::open(drive, true).map_err(|e| e.to_string())?;
    let identity = mmc::inquiry(&mut transport).map_err(|e| e.to_string())?;
    let profile = linux_calibration_profile(&identity)?;
    let mut drive = Mt1809Drive::with_cdb_profile(transport, profile);
    if profile.short_xdata_cdb {
        drive.set_sample_mode(SampleMode::UsbBlankLpp);
    }
    Ok(drive)
}

#[cfg(target_os = "linux")]
fn linux_calibration_profile(identity: &InquiryInfo) -> Result<DebugCdbProfile, String> {
    match (identity.vendor.as_str(), identity.product.as_str(), identity.revision.as_str()) {
        ("PIONEER", "DVD-RW DVR-220L", _) => Ok(DebugCdbProfile::MT1809),
        ("ASUS", "SDRW-08D2S-U", "A814") => Ok(DebugCdbProfile::ASUS_A814),
        _ => Err(format!(
            "{} {} (Rev {}) has no supported Linux calibration driver. Use 'info' to inspect the disc with standard MMC commands.",
            identity.vendor, identity.product, identity.revision
        )),
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SamplerChoice {
    Auto,
    Dram,
    Legacy,
    Snapshot,
}

// MMC disc status bits 0..1 must report empty. Bit 4 identifies erasable media.
fn asus_blank_medium(profile: u16, status: u8) -> Option<&'static str> {
    match (profile, status & 0x13) {
        (0x0011, 0x00) => Some("DVD-R"),
        (0x0014, 0x10) => Some("DVD-RW"),
        _ => None,
    }
}

fn cmd_calibrate(drive_arg: &str, args: &[String]) -> Result<(), String> {
    let mut mode = CalibrationMode::BlankLpp;
    let mut sampler = SamplerChoice::Auto;
    let mut anchors: Option<usize> = None;
    let mut window_s: Option<f64> = None;
    let mut settle_s: Option<f64> = None;
    let mut speed_kbps: Option<u16> = None;
    let mut lba_start: Option<u32> = None;
    let mut lba_end: Option<u32> = None;
    let mut out_path: Option<String> = None;
    let mut export_dis_path: Option<String> = None;
    let mut fit_order: Option<PitchFitOrder> = None; // DRAM 高精度默认 5 参数，其余默认 3 参数
    let mut total_sectors: Option<u32> = None;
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
            "--sampler" => {
                i += 1;
                let v = args.get(i).ok_or("--sampler requires a value")?;
                sampler = match v.as_str() {
                    "auto" => SamplerChoice::Auto,
                    "dram" => SamplerChoice::Dram,
                    "legacy" => SamplerChoice::Legacy,
                    "snapshot" => SamplerChoice::Snapshot,
                    other => {
                        return Err(format!(
                            "unknown sampler '{other}' (use auto|dram|legacy|snapshot)"
                        ))
                    }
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
                fit_order = Some(match v.as_str() {
                    "2" => PitchFitOrder::Constant,
                    "3" => PitchFitOrder::Linear,
                    "5" => PitchFitOrder::Cubic,
                    other => return Err(format!("invalid --fit-order '{other}' (use 2, 3, or 5)")),
                });
            }
            "--total-sectors" => {
                i += 1;
                total_sectors = Some(parse_u32_auto(
                    args.get(i).ok_or("--total-sectors requires a value")?,
                )?);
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

    let mut drv = open_calibration_drive(drive_arg)?;
    let info = drv.get_drive_info().map_err(|e| e.to_string())?;
    if info.profile_id == 0x0000 {
        return Err(
            "No disc detected in drive; please insert a supported disc before calibrating".to_string(),
        );
    }
    let usb_blank = drv.sample_mode() == SampleMode::UsbBlankLpp;
    let use_a814_snapshot = sampler == SamplerChoice::Snapshot;
    if use_a814_snapshot && !usb_blank {
        return Err("The snapshot sampler requires an ASUS A814 with F1/E0 firmware".into());
    }
    if usb_blank {
        let medium = asus_blank_medium(info.profile_id, info.disc_status)
            .filter(|_| mode == CalibrationMode::BlankLpp)
            .ok_or("ASUS A814 requires a blank sequential DVD-R or DVD-RW in blank mode")?;
        println!("Detected blank sequential {medium} (0x{:04X})", info.profile_id);
        if sampler == SamplerChoice::Dram || speed_kbps.is_some() {
            return Err("ASUS A814 calibration uses USB sampling at the drive's existing speed".into());
        }
    }
    let total_sectors = match total_sectors {
        Some(sectors) => sectors,
        None if usb_blank => {
            mmc::read_blank_capacity(drv.protocol_mut().transport_mut()).map_err(|e| e.to_string())?
        }
        None => DVD_DEFAULT_TOTAL_SECTORS,
    };
    let has_custom_fw = !usb_blank && drv.has_custom_firmware();
    let use_dram = match sampler {
        SamplerChoice::Auto => has_custom_fw,
        SamplerChoice::Dram => {
            if !has_custom_fw {
                return Err(
                    "DRAM recorder mode requires custom firmware (0xF1 0xE0/0xE1 not detected); use --sampler legacy on stock firmware".to_string()
                );
            }
            true
        }
        SamplerChoice::Legacy | SamplerChoice::Snapshot => false,
    };

    let mut cfg = match (mode, use_dram) {
        (CalibrationMode::BlankLpp, true) => CalibrationConfig::blank_dvdr_dram_default(),
        (CalibrationMode::BlankLpp, false) => CalibrationConfig::blank_dvdr_default(),
        (CalibrationMode::RecordedSector, _) => CalibrationConfig::recorded_dvdr_default(),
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

    if usb_blank && cfg.lba_end >= total_sectors {
        return Err(format!("Last anchor exceeds the blank track capacity ({total_sectors} sectors)"));
    }
    if use_a814_snapshot {
        drv.set_sample_mode(SampleMode::UsbA814Snapshot);
    } else if !usb_blank {
        match mode {
            CalibrationMode::BlankLpp => drv.set_sample_mode(SampleMode::BlankFast3Byte),
            CalibrationMode::RecordedSector => drv.set_sample_mode(SampleMode::Full24BitLpp),
        }
    }
    let sampler_name = if use_a814_snapshot {
        "ASUS F1/E0"
    } else if usb_blank {
        "USB LPP"
    } else if use_dram {
        "DRAM"
    } else {
        "Legacy"
    };

    println!(
        "Calibrating {} {} | MID={} | Mode={:?} | Sampler={} | Anchors={} | Window={:.2}s | Settle={:.2}s | LBA=0x{:06X}..0x{:06X}",
        info.vendor,
        info.product,
        if info.media_id.is_empty() { "N/A" } else { &info.media_id },
        cfg.mode,
        sampler_name,
        cfg.anchor_count,
        cfg.window_s,
        cfg.settle_s,
        cfg.lba_start,
        cfg.lba_end,
    );

    let report = if use_dram {
        let mut dram_hal = DramCalibrationSampler::new(&mut drv);
        calibrate_disc(&mut dram_hal, &cfg).map_err(|e| e.to_string())?
    } else {
        calibrate_disc(&mut drv, &cfg).map_err(|e| e.to_string())?
    };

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
        let resolved_fit_order = fit_order.unwrap_or(PitchFitOrder::Linear);
        let preset = export_to_discimage(
            &report.model,
            total_sectors,
            channel_bit_nm,
            resolved_fit_order,
        );
        let json = serde_json::to_string_pretty(&preset).map_err(|e| e.to_string())?;
        fs::write(&path, json).map_err(|e| format!("write {path}: {e}"))?;
        println!(
            "Exported {:?} DiscImageStudio preset -> {path} (r0={:.7}, r1={:.7}, c1={:.5e}, c2={:.5e}, c3={:.5e}, RMS={:.4} deg)",
            resolved_fit_order,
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

#[cfg(all(test, target_os = "linux"))]
mod tests {
    use super::*;

    #[test]
    fn asus_media_detection_requires_matching_blank_sequential_media() {
        assert_eq!(asus_blank_medium(0x11, 0), Some("DVD-R"));
        assert_eq!(asus_blank_medium(0x14, 0x10), Some("DVD-RW"));
        for (profile, status) in [
            (0x11, 1), (0x11, 2), (0x11, 0x10), (0x14, 0), (0x14, 0x11),
            (0x14, 0x12), (0x14, 0xff), (0x13, 0x10), (0x1a, 0x10), (0, 0),
        ] {
            assert_eq!(asus_blank_medium(profile, status), None);
        }
    }

    #[test]
    fn calibration_requires_a_supported_drive_identity() {
        let asus = InquiryInfo {
            vendor: "ASUS".into(),
            product: "SDRW-08D2S-U".into(),
            revision: "A814".into(),
        };
        let pioneer = InquiryInfo {
            vendor: "PIONEER".into(),
            product: "DVD-RW DVR-220L".into(),
            revision: "1.00".into(),
        };
        assert!(linux_calibration_profile(&asus).unwrap().short_xdata_cdb);
        assert!(!linux_calibration_profile(&pioneer).unwrap().short_xdata_cdb);
        let unverified = InquiryInfo { revision: "A815".into(), ..asus };
        assert!(linux_calibration_profile(&unverified).unwrap_err().contains("A815"));
    }
}
