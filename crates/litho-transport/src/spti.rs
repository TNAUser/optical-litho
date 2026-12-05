//! Windows SCSI Pass-Through Direct (SPTI) 真实传输层。
//!
//! 直接通过 `kernel32.dll` 原生 FFI 调用 `CreateFileW` / `DeviceIoControl` / `CloseHandle`，
//! 零外部 crate 依赖，与 `ntddscsi.h` 及 `mt1809-litho/scsi.py` 结构体布局严格 1:1 对齐。

use std::ffi::c_void;
use std::os::windows::ffi::OsStrExt;
use std::ptr;

use crate::{Result, ScsiTransport, TransportError};

const GENERIC_READ: u32 = 0x8000_0000;
const GENERIC_WRITE: u32 = 0x4000_0000;
const FILE_SHARE_READ: u32 = 0x0000_0001;
const FILE_SHARE_WRITE: u32 = 0x0000_0002;
const OPEN_EXISTING: u32 = 3;
const INVALID_HANDLE_VALUE: isize = -1;

/// `CTL_CODE(IOCTL_SCSI_BASE, 0x0405, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)`
pub const IOCTL_SCSI_PASS_THROUGH_DIRECT: u32 = 0x0004_D014;

pub const SCSI_IOCTL_DATA_OUT: u8 = 0;
pub const SCSI_IOCTL_DATA_IN: u8 = 1;
pub const SCSI_IOCTL_DATA_UNSPECIFIED: u8 = 2;

const SENSE_BUFFER_LEN: usize = 32;

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub(crate) struct ScsiPassThroughDirect {
    pub length: u16,
    pub scsi_status: u8,
    pub path_id: u8,
    pub target_id: u8,
    pub lun: u8,
    pub cdb_length: u8,
    pub sense_info_length: u8,
    pub data_in: u8,
    pub data_transfer_length: u32,
    pub time_out_value: u32,
    pub data_buffer: *mut c_void,
    pub sense_info_offset: u32,
    pub cdb: [u8; 16],
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub(crate) struct ScsiPassThroughDirectWithSense {
    pub sptd: ScsiPassThroughDirect,
    pub sense: [u8; SENSE_BUFFER_LEN],
}

impl Default for ScsiPassThroughDirectWithSense {
    fn default() -> Self {
        Self {
            sptd: ScsiPassThroughDirect {
                length: std::mem::size_of::<ScsiPassThroughDirect>() as u16,
                scsi_status: 0,
                path_id: 0,
                target_id: 0,
                lun: 0,
                cdb_length: 0,
                sense_info_length: SENSE_BUFFER_LEN as u8,
                data_in: SCSI_IOCTL_DATA_UNSPECIFIED,
                data_transfer_length: 0,
                time_out_value: 15,
                data_buffer: ptr::null_mut(),
                sense_info_offset: std::mem::offset_of!(ScsiPassThroughDirectWithSense, sense)
                    as u32,
                cdb: [0u8; 16],
            },
            sense: [0u8; SENSE_BUFFER_LEN],
        }
    }
}

#[link(name = "kernel32")]
unsafe extern "system" {
    fn CreateFileW(
        lp_file_name: *const u16,
        dw_desired_access: u32,
        dw_share_mode: u32,
        lp_security_attributes: *mut c_void,
        dw_creation_disposition: u32,
        dw_flags_and_attributes: u32,
        h_template_file: isize,
    ) -> isize;

    fn DeviceIoControl(
        h_device: isize,
        dw_io_control_code: u32,
        lp_in_buffer: *mut c_void,
        n_in_buffer_size: u32,
        lp_out_buffer: *mut c_void,
        n_out_buffer_size: u32,
        lp_bytes_returned: *mut u32,
        lp_overlapped: *mut c_void,
    ) -> i32;

    fn CloseHandle(h_object: isize) -> i32;
    fn GetLastError() -> u32;
}

/// 将用户输入的盘符（如 `"F"`, `"F:"`, `"F:\\"`, `r"\\.\F:"`）规范化为 `\\.\X:` 路径。
pub fn normalize_drive_path(drive: &str) -> Result<String> {
    let trimmed = drive.trim();
    if trimmed.is_empty() {
        return Err(TransportError::Io("empty drive path".to_string()));
    }
    if trimmed.starts_with(r"\\.\") {
        return Ok(trimmed.trim_end_matches('\\').to_string());
    }
    let letter = trimmed
        .trim_end_matches('\\')
        .trim_end_matches(':')
        .trim();
    if letter.len() != 1 || !letter.chars().all(|c| c.is_ascii_alphabetic()) {
        return Err(TransportError::Io(format!(
            "invalid Windows drive specifier: '{drive}'"
        )));
    }
    Ok(format!(r"\\.\{}:", letter.to_ascii_uppercase()))
}

/// Windows SPTI 光驱传输句柄（RAII：`Drop` 时自动 `CloseHandle`）。
pub struct SptiTransport {
    handle: isize,
    device_path: String,
}

// SAFETY: Win32 文件句柄本身可安全跨线程转移所有权（并发访问由 `&mut self` 独占保证）。
unsafe impl Send for SptiTransport {}

impl SptiTransport {
    /// 打开指定光驱盘符（例如 `"F"`、`"F:"` 或 `r"\\.\F:"`）。
    pub fn open(drive: &str) -> Result<Self> {
        let device_path = normalize_drive_path(drive)?;
        let wide: Vec<u16> = std::ffi::OsStr::new(&device_path)
            .encode_wide()
            .chain(std::iter::once(0))
            .collect();

        // SAFETY: `wide` 是有效的以 NUL 结尾的 UTF-16 字符串，所有指针参数均为合法只读/空值。
        let handle = unsafe {
            CreateFileW(
                wide.as_ptr(),
                GENERIC_READ | GENERIC_WRITE,
                FILE_SHARE_READ | FILE_SHARE_WRITE,
                ptr::null_mut(),
                OPEN_EXISTING,
                0,
                0,
            )
        };

        if handle == INVALID_HANDLE_VALUE || handle == 0 {
            let err = unsafe { GetLastError() };
            return Err(TransportError::Io(format!(
                "CreateFileW({device_path}) failed with Win32 error {err} (check privileges or drive letter)"
            )));
        }

        Ok(Self {
            handle,
            device_path,
        })
    }

    pub fn device_path(&self) -> &str {
        &self.device_path
    }

    fn execute(
        &mut self,
        cdb: &[u8],
        direction: u8,
        data_buf: Option<&mut [u8]>,
        timeout_s: u32,
    ) -> Result<()> {
        if cdb.is_empty() || cdb.len() > 16 {
            return Err(TransportError::Io(format!(
                "invalid CDB length: {} (must be 1..=16)",
                cdb.len()
            )));
        }

        let mut req = ScsiPassThroughDirectWithSense::default();
        req.sptd.cdb_length = cdb.len() as u8;
        req.sptd.data_in = direction;
        req.sptd.time_out_value = timeout_s.max(1);
        req.sptd.cdb[..cdb.len()].copy_from_slice(cdb);

        let mut dummy = [0u8; 1];
        if let Some(buf) = data_buf {
            req.sptd.data_transfer_length = buf.len() as u32;
            req.sptd.data_buffer = if buf.is_empty() {
                dummy.as_mut_ptr().cast::<c_void>()
            } else {
                buf.as_mut_ptr().cast::<c_void>()
            };
        } else {
            req.sptd.data_transfer_length = 0;
            req.sptd.data_buffer = ptr::null_mut();
        }

        let req_size = std::mem::size_of::<ScsiPassThroughDirectWithSense>() as u32;
        let mut bytes_returned: u32 = 0;

        // SAFETY: `self.handle` 是有效的打开句柄；`req` 与 `data_buf` 在本次同步 IOCTL 调用期间保持有效且独占可变借用。
        let ok = unsafe {
            DeviceIoControl(
                self.handle,
                IOCTL_SCSI_PASS_THROUGH_DIRECT,
                (&raw mut req).cast::<c_void>(),
                req_size,
                (&raw mut req).cast::<c_void>(),
                req_size,
                &raw mut bytes_returned,
                ptr::null_mut(),
            )
        };

        if ok == 0 {
            let err = unsafe { GetLastError() };
            return Err(TransportError::Io(format!(
                "DeviceIoControl(SPTI, op=0x{:02X}) on {} failed with Win32 error {err}",
                cdb[0], self.device_path
            )));
        }

        if req.sptd.scsi_status != 0 {
            let sk = req.sense[2] & 0x0F;
            let asc = req.sense[12];
            let ascq = req.sense[13];
            return Err(TransportError::ScsiSense {
                status: req.sptd.scsi_status,
                sk,
                asc,
                ascq,
            });
        }

        Ok(())
    }
}

impl Drop for SptiTransport {
    fn drop(&mut self) {
        if self.handle != INVALID_HANDLE_VALUE && self.handle != 0 {
            // SAFETY: 句柄仅在 Drop 中关闭一次。
            unsafe {
                CloseHandle(self.handle);
            }
            self.handle = INVALID_HANDLE_VALUE;
        }
    }
}

impl ScsiTransport for SptiTransport {
    fn no_data(&mut self, cdb: &[u8], timeout_s: u32) -> Result<()> {
        self.execute(cdb, SCSI_IOCTL_DATA_UNSPECIFIED, None, timeout_s)
    }

    fn data_in(&mut self, cdb: &[u8], len: usize, timeout_s: u32) -> Result<Vec<u8>> {
        let mut buf = vec![0u8; len];
        self.execute(cdb, SCSI_IOCTL_DATA_IN, Some(&mut buf), timeout_s)?;
        Ok(buf)
    }

    fn data_out(&mut self, cdb: &[u8], payload: &[u8], timeout_s: u32) -> Result<()> {
        let mut buf = payload.to_vec();
        self.execute(cdb, SCSI_IOCTL_DATA_OUT, Some(&mut buf), timeout_s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::{offset_of, size_of};

    #[test]
    fn sptd_layout_matches_windows_abi() {
        // 64-bit Windows: SCSI_PASS_THROUGH_DIRECT = 56 bytes (ptr aligned to 8)
        // 32-bit Windows: SCSI_PASS_THROUGH_DIRECT = 44 bytes
        #[cfg(target_pointer_width = "64")]
        {
            assert_eq!(size_of::<ScsiPassThroughDirect>(), 56);
            assert_eq!(offset_of!(ScsiPassThroughDirect, data_transfer_length), 12);
            assert_eq!(offset_of!(ScsiPassThroughDirect, time_out_value), 16);
            assert_eq!(offset_of!(ScsiPassThroughDirect, data_buffer), 24);
            assert_eq!(offset_of!(ScsiPassThroughDirect, sense_info_offset), 32);
            assert_eq!(offset_of!(ScsiPassThroughDirect, cdb), 36);
            assert_eq!(offset_of!(ScsiPassThroughDirectWithSense, sense), 56);
            assert_eq!(size_of::<ScsiPassThroughDirectWithSense>(), 88);
        }
        #[cfg(target_pointer_width = "32")]
        {
            assert_eq!(size_of::<ScsiPassThroughDirect>(), 44);
            assert_eq!(offset_of!(ScsiPassThroughDirect, data_buffer), 20);
            assert_eq!(offset_of!(ScsiPassThroughDirect, sense_info_offset), 24);
            assert_eq!(offset_of!(ScsiPassThroughDirect, cdb), 28);
            assert_eq!(offset_of!(ScsiPassThroughDirectWithSense, sense), 44);
            assert_eq!(size_of::<ScsiPassThroughDirectWithSense>(), 76);
        }
    }

    #[test]
    fn normalize_drive_path_variants() {
        assert_eq!(normalize_drive_path("f").unwrap(), r"\\.\F:");
        assert_eq!(normalize_drive_path("F:").unwrap(), r"\\.\F:");
        assert_eq!(normalize_drive_path(r"F:\").unwrap(), r"\\.\F:");
        assert_eq!(normalize_drive_path(r"\\.\F:").unwrap(), r"\\.\F:");
        assert!(normalize_drive_path("").is_err());
        assert!(normalize_drive_path("12:").is_err());
    }
}
