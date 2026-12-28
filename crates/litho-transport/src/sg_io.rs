//! Linux SCSI transport for optical device nodes such as /dev/sr0.

use std::fs::{File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::Path;

use libc::{c_int, c_uchar, c_uint, c_ulong, c_ushort, c_void};

use crate::{Result, ScsiTransport, TransportError};

const SG_IO: c_ulong = 0x2285;
const SG_DXFER_NONE: c_int = -1;
const SG_DXFER_TO_DEV: c_int = -2;
const SG_DXFER_FROM_DEV: c_int = -3;
const SG_INFO_OK_MASK: c_uint = 1;

// Linux sg_io_hdr_t from <scsi/sg.h>.
#[repr(C)]
struct SgIoHeader {
    interface_id: c_int,
    dxfer_direction: c_int,
    cmd_len: c_uchar,
    mx_sb_len: c_uchar,
    iovec_count: c_ushort,
    dxfer_len: c_uint,
    dxferp: *mut c_void,
    cmdp: *const u8,
    sbp: *mut u8,
    timeout: c_uint,
    flags: c_uint,
    pack_id: c_int,
    usr_ptr: *mut c_void,
    status: c_uchar,
    masked_status: c_uchar,
    msg_status: c_uchar,
    sb_len_wr: c_uchar,
    host_status: c_ushort,
    driver_status: c_ushort,
    resid: c_int,
    duration: c_uint,
    info: c_uint,
}

pub struct SgIoTransport {
    file: File,
}

impl SgIoTransport {
    pub fn open(path: impl AsRef<Path>, writable: bool) -> Result<Self> {
        let path = path.as_ref();
        let file = OpenOptions::new()
            .read(true)
            .write(writable)
            .custom_flags(libc::O_NONBLOCK)
            .open(path)
            .map_err(|error| TransportError::Io(format!("open {}: {error}", path.display())))?;
        Ok(Self { file })
    }

    fn execute(
        &mut self,
        cdb: &[u8],
        direction: c_int,
        buffer: &mut [u8],
        timeout_s: u32,
    ) -> Result<usize> {
        if !(6..=16).contains(&cdb.len()) {
            return Err(TransportError::Io(format!(
                "invalid CDB length {}",
                cdb.len()
            )));
        }
        let length = c_uint::try_from(buffer.len())
            .map_err(|_| TransportError::Io("SG_IO transfer too large".into()))?;
        let mut sense = [0u8; 64];
        // SAFETY: All fields are integers or nullable raw pointers. The kernel
        // requires unused input and output fields to be zero-initialized.
        let mut header: SgIoHeader = unsafe { std::mem::zeroed() };
        header.interface_id = c_int::from(b'S');
        header.dxfer_direction = direction;
        header.cmd_len = cdb.len() as c_uchar;
        header.mx_sb_len = sense.len() as c_uchar;
        header.dxfer_len = length;
        if !buffer.is_empty() {
            header.dxferp = buffer.as_mut_ptr().cast();
        }
        header.cmdp = cdb.as_ptr();
        header.sbp = sense.as_mut_ptr();
        header.timeout = timeout_s.saturating_mul(1000).clamp(1, c_uint::MAX - 1);

        // SAFETY: SG_IO is synchronous and the header, CDB, data, and sense
        // buffers remain valid for the duration of the call.
        if unsafe { libc::ioctl(self.file.as_raw_fd(), SG_IO, &mut header) } < 0 {
            return Err(TransportError::Io(format!(
                "SG_IO opcode 0x{:02X}: {}",
                cdb[0],
                io::Error::last_os_error()
            )));
        }
        if header.host_status != 0 || (header.status == 0 && header.info & SG_INFO_OK_MASK != 0) {
            return Err(TransportError::Io(format!(
                "SG_IO opcode 0x{:02X}: host=0x{:04X}, driver=0x{:04X}, status=0x{:02X}",
                cdb[0], header.host_status, header.driver_status, header.status
            )));
        }
        if header.status != 0 {
            let sense_len = usize::from(header.sb_len_wr).min(sense.len());
            let (sk, asc, ascq) = parse_sense(&sense[..sense_len]);
            return Err(TransportError::ScsiSense {
                status: header.status,
                sk,
                asc,
                ascq,
            });
        }
        if header.resid < 0 || header.resid as usize > buffer.len() {
            return Err(TransportError::Io(format!(
                "invalid SG_IO residual {}",
                header.resid
            )));
        }
        Ok(buffer.len() - header.resid as usize)
    }
}

impl ScsiTransport for SgIoTransport {
    fn no_data(&mut self, cdb: &[u8], timeout_s: u32) -> Result<()> {
        self.execute(cdb, SG_DXFER_NONE, &mut [], timeout_s)?;
        Ok(())
    }

    fn data_in(&mut self, cdb: &[u8], len: usize, timeout_s: u32) -> Result<Vec<u8>> {
        let mut buffer = vec![0; len];
        let transferred = self.execute(cdb, SG_DXFER_FROM_DEV, &mut buffer, timeout_s)?;
        buffer.truncate(transferred);
        Ok(buffer)
    }

    fn data_out(&mut self, cdb: &[u8], payload: &[u8], timeout_s: u32) -> Result<()> {
        let mut buffer = payload.to_vec();
        let transferred = self.execute(cdb, SG_DXFER_TO_DEV, &mut buffer, timeout_s)?;
        if transferred != payload.len() {
            return Err(TransportError::Io(format!(
                "short SG_IO write: {transferred} of {} bytes",
                payload.len()
            )));
        }
        Ok(())
    }
}

fn parse_sense(sense: &[u8]) -> (u8, u8, u8) {
    match sense {
        [code, _, key, ..] if matches!(code & 0x7f, 0x70 | 0x71) => (
            key & 0x0f,
            sense.get(12).copied().unwrap_or(0),
            sense.get(13).copied().unwrap_or(0),
        ),
        [code, key, asc, ascq, ..] if matches!(code & 0x7f, 0x72 | 0x73) => {
            (key & 0x0f, *asc, *ascq)
        }
        _ => (0, 0, 0),
    }
}

#[cfg(test)]
mod tests {
    use super::parse_sense;

    #[test]
    fn decodes_fixed_and_descriptor_sense() {
        let fixed = [0xf0, 0, 0xe6, 0, 0, 0, 0, 6, 0, 0, 0, 0, 0x28, 0];
        assert_eq!(parse_sense(&fixed), (6, 0x28, 0));
        assert_eq!(parse_sense(&[0x72, 2, 0x3a, 0]), (2, 0x3a, 0));
        assert_eq!(parse_sense(&[0x70]), (0, 0, 0));
    }
}
