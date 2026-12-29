#!/usr/bin/env python3
"""Back up, install, or verify the qualified ASUS A814 firmware on Linux."""
import argparse
import ctypes as C
import fcntl
import hashlib
import os
from pathlib import Path
import stat
import time

BOOT = b"ASUS    SDRW-08D2S-U    BOOT"
APPLICATION = b"ASUS    SDRW-08D2S-U    A814"
INQUIRY = bytes.fromhex("12 00 00 00 24 00")
ENTER_BOOT = bytes.fromhex("3b 06 67 78 89 9a 00 00 00 00")
STOCK_SHA256 = "b2f091f4b43406b83632ae04abf808db0ad6c1252cfa74125dff5cbbdd0e418b"
PATCH_SHA256 = "516c5b1d5cd5a802cc93853343d69ad4734026d939e8d5f69b31f46be1b34318"
ROM_SIZE = 0x100000
BOOT_END = 0xB000
WINDOW = 0x40000
STAGE_CHUNK = 0x1000
READ_CHUNK = 0x8000


class FirmwareError(Exception):
    pass


class SgIoHeader(C.Structure):
    _fields_ = [
        ("interface_id", C.c_int),
        ("dxfer_direction", C.c_int),
        ("cmd_len", C.c_ubyte),
        ("mx_sb_len", C.c_ubyte),
        ("iovec_count", C.c_ushort),
        ("dxfer_len", C.c_uint),
        ("dxferp", C.c_void_p),
        ("cmdp", C.c_void_p),
        ("sbp", C.c_void_p),
        ("timeout", C.c_uint),
        ("flags", C.c_uint),
        ("pack_id", C.c_int),
        ("usr_ptr", C.c_void_p),
        ("status", C.c_ubyte),
        ("masked_status", C.c_ubyte),
        ("msg_status", C.c_ubyte),
        ("sb_len_wr", C.c_ubyte),
        ("host_status", C.c_ushort),
        ("driver_status", C.c_ushort),
        ("resid", C.c_int),
        ("duration", C.c_uint),
        ("info", C.c_uint),
    ]


def buffer_cdb(opcode, mode, offset, length):
    return bytes((opcode, mode, 0)) + offset.to_bytes(3, "big") + length.to_bytes(3, "big") + b"\0"


COMMIT = buffer_cdb(0x3B, 7, BOOT_END, 0)
DESCRIPTOR = range(0x82BD, 0x82C9)
READ_REGISTERS = {*DESCRIPTOR, 0x034D, 0x035B, 0x035C, 0x035D, 0x035E,
                  0x4000, 0x4098, 0x48A0, 0x48A5, 0x48AC}


class AsusBoot:
    def __init__(self, fd):
        self.fd = fd

    def _send(self, cdb, receive=0, payload=b"", timeout=3000):
        if receive and payload:
            raise FirmwareError("Simultaneous data-in and data-out are unsupported.")
        direction = -3 if receive else -2 if payload else -1
        length = receive or len(payload)
        data = C.create_string_buffer(payload, length) if payload else C.create_string_buffer(length) if length else None
        command, sense = C.create_string_buffer(cdb), C.create_string_buffer(32)
        header = SgIoHeader(
            interface_id=ord("S"), dxfer_direction=direction, cmd_len=len(cdb),
            mx_sb_len=len(sense), dxfer_len=length, dxferp=C.addressof(data) if data is not None else None,
            cmdp=C.addressof(command), sbp=C.addressof(sense), timeout=timeout,
        )
        fcntl.ioctl(self.fd, 0x2285, header)
        if header.status or header.host_status or header.driver_status or header.resid or header.info & 1:
            raise FirmwareError(
                f"SCSI {cdb.hex(' ')}: status={header.status:02x} host={header.host_status:04x} "
                f"driver={header.driver_status:04x} resid={header.resid} "
                f"sense={sense.raw[:header.sb_len_wr].hex(' ')}"
            )
        return data.raw if receive else b""

    def identity(self):
        return self._send(INQUIRY, receive=36)[8:36]

    def enter_boot(self):
        if self.identity() != APPLICATION:
            raise FirmwareError("Expected the ASUS A814 application before requesting BOOT.")
        self._send(ENTER_BOOT, timeout=10000)
        if self.identity() != BOOT:
            raise FirmwareError("The BOOT transition has not been confirmed. Do not retry blindly.")

    def require_boot(self):
        if self.identity() != BOOT:
            raise FirmwareError("Expected ASUS SDRW-08D2S-U BOOT.")

    def register(self, address):
        if address not in READ_REGISTERS:
            raise FirmwareError("Unexpected register read.")
        cdb = b"\xf1\x02\0\0" + address.to_bytes(2, "big") + b"\x01\0\0\0"
        return self._send(cdb, receive=4)[3]

    def _write_pointer(self, address, value):
        if (address, value) not in ((0x034D, 0), (0x4091, 0), (0x4092, 0x38), (0x4093, 6)):
            raise FirmwareError("Unexpected volatile pointer write.")
        cdb = b"\xf1\x01\0\0" + address.to_bytes(2, "big") + bytes((0, 0, 0, value))
        self._send(cdb)

    def idle(self):
        return self.register(0x48AC) == 0 and not (self.register(0x48A5) & 0x18)

    def _wait_ram(self):
        for _ in range(10):
            if not (self.register(0x4000) & 0x80):
                return
            time.sleep(0.01)
        raise FirmwareError("Controller RAM port remained busy.")

    def staged_operand(self):
        self._wait_ram()
        for address, value in ((0x4091, 0), (0x4092, 0x38), (0x4093, 6)):
            self._write_pointer(address, value)
        self.register(0x4098)
        self._wait_ram()
        return self.register(0x4098)

    def staging_offset(self):
        return int.from_bytes(bytes(self.register(address) for address in range(0x035B, 0x035F)), "big")

    def read_descriptor(self):
        data = bytes(self.register(address) for address in DESCRIPTOR)
        return tuple(int.from_bytes(data[i:i+4], "big") for i in (0, 4, 8))

    def clear_read_destination(self):
        high = self.register(0x034D)
        if high:
            # BOOT's READ BUFFER handler clears the low 24 bits but can leave
            # the preceding flash checksum in the high byte after mode 1.
            mode = self.register(0x48A0) & 3
            if mode != 1 or self.read_descriptor()[1] != high << 24:
                raise FirmwareError("Unexpected BOOT read destination. No RAM pointer write attempted.")
            self._write_pointer(0x034D, 0)
            if self.register(0x034D) != 0:
                raise FirmwareError("Could not clear the volatile read destination.")
            print(f"Cleared stale RAM read destination {high:02x} -> 00.", flush=True)

    def read_flash(self):
        self.require_boot()
        if not self.idle():
            raise FirmwareError("The updater or SPI controller is busy.")
        # Prime the descriptor with a short data-in buffer read to establish how the
        # high byte in IRAM maps to the recorded transfer destination.
        if self.register(0x034D):
            self._send(buffer_cdb(0x3C, 6, 0, 8), receive=8)
        self.clear_read_destination()
        image = bytearray()
        for offset in range(0, ROM_SIZE, READ_CHUNK):
            cdb = buffer_cdb(0x3C, 6, offset, READ_CHUNK)
            data = self._send(cdb, receive=READ_CHUNK)
            if self.read_descriptor() != (offset, 0, READ_CHUNK):
                raise FirmwareError(f"Unverified flash transfer descriptor at {offset:#08x}.")
            image.extend(data)
        return bytes(image)

    def stage(self, data):
        if len(data) != WINDOW:
            raise FirmwareError("Expected exactly one shifted window.")
        for offset in range(0, WINDOW, STAGE_CHUNK):
            cdb = buffer_cdb(0x3B, 6, offset, STAGE_CHUNK)
            self._send(cdb, payload=data[offset:offset+STAGE_CHUNK])
        # Firmware can map this transfer to RAM address zero. Use matching
        # bytes at both destinations so the alternate mapping is harmless.
        self._send(buffer_cdb(0x3B, 6, WINDOW, STAGE_CHUNK), payload=data[:STAGE_CHUNK])
        for offset in range(0, WINDOW, STAGE_CHUNK):
            cdb = buffer_cdb(0x3C, 2, offset, STAGE_CHUNK)
            if self._send(cdb, receive=STAGE_CHUNK) != data[offset:offset+STAGE_CHUNK]:
                raise FirmwareError(f"RAM verification failed at {offset:#08x}. No commit sent.")
        if self.staged_operand() != data[0x3806] or not self.idle() or self.staging_offset() != WINDOW:
            raise FirmwareError("Final mode 1 check failed. No commit sent.")

    def commit_once(self):
        self._send(COMMIT, timeout=180000)

    def wait_post_commit(self):
        # The command can acknowledge before its internal erase completes.
        time.sleep(20)
        deadline = time.monotonic() + 180
        idle_samples = 0
        while time.monotonic() < deadline:
            try:
                idle_samples = idle_samples + 1 if self.identity() == BOOT and self.idle() else 0
                if idle_samples == 2:
                    return
            except (OSError, FirmwareError):
                idle_samples = 0
            time.sleep(2)
        raise FirmwareError("Could not confirm idle BOOT state after the commit.")


def qualified_images(original, candidate):
    if hashlib.sha256(original).hexdigest() != STOCK_SHA256:
        raise FirmwareError("Expected the hardware-qualified stock flash image.")
    if hashlib.sha256(candidate).hexdigest() != PATCH_SHA256:
        raise FirmwareError("Expected the hardware-qualified F1/E0 patch image.")
    end = BOOT_END + WINDOW
    if candidate[:BOOT_END] != original[:BOOT_END] or candidate[end:] != original[end:]:
        raise FirmwareError("Patched image has differences outside the permitted window.")
    return candidate[BOOT_END:end]


def install(drive, original, candidate):
    staging = qualified_images(original, candidate)
    print("Reading the full stock flash before staging.", flush=True)
    if drive.read_flash() != original:
        raise FirmwareError("Physical baseline differs byte for byte. No commit sent.")
    drive.stage(staging)
    print("RAM and mode 1 input verified. Sending one commit. Keep USB powered.", flush=True)
    try:
        drive.commit_once()
    except (OSError, FirmwareError) as error:
        print(f"Commit response uncertain: {error}", flush=True)
    try:
        drive.wait_post_commit()
        return drive.read_flash()
    except (OSError, FirmwareError) as error:
        raise FirmwareError(
            f"A commit was attempted. Verification failed: {error}. Keep USB powered and do not retry."
        ) from error


def compare_readback(actual, original, candidate):
    if len(actual) != ROM_SIZE:
        raise FirmwareError("Incomplete flash readback. Do not retry the commit.")
    print(f"SHA-256 {hashlib.sha256(actual).hexdigest()}.", flush=True)
    if actual[:BOOT_END] != original[:BOOT_END]:
        raise FirmwareError("Bootloader differs. Keep USB powered and do not retry.")
    print("Bootloader matches stock byte for byte.", flush=True)
    if actual != candidate:
        raise FirmwareError("Full flash differs from the patch. Keep USB powered and do not retry.")
    print("Full flash matches the patch byte for byte.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    commands.add_parser("enter-boot").add_argument("device", type=Path)
    backup = commands.add_parser("backup")
    backup.add_argument("device", type=Path)
    backup.add_argument("out", type=Path)
    for name in ("install", "verify"):
        command = commands.add_parser(name)
        for arg in ("device", "original", "candidate", "out"):
            command.add_argument(arg, type=Path)
        if name == "install":
            command.add_argument("--commit", action="store_true", required=True)
    args = parser.parse_args()
    try:
        original = candidate = None
        if args.action in ("install", "verify"):
            original, candidate = args.original.read_bytes(), args.candidate.read_bytes()
            qualified_images(original, candidate)
        fd = os.open(args.device, os.O_RDWR | os.O_NONBLOCK | os.O_CLOEXEC)
        try:
            mode = os.fstat(fd).st_mode
            if not (stat.S_ISBLK(mode) or stat.S_ISCHR(mode)):
                raise FirmwareError("Expected a SCSI device.")
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            drive = AsusBoot(fd)
            if args.action == "enter-boot":
                drive.enter_boot()
                print("BOOT confirmed.")
                return
            output = os.open(args.out, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_CLOEXEC, 0o600)
            with os.fdopen(output, "wb") as file:
                data = install(drive, original, candidate) if args.action == "install" else drive.read_flash()
                file.write(data)
            if args.action != "backup":
                compare_readback(data, original, candidate)
        finally:
            os.close(fd)
    except (OSError, FirmwareError) as error:
        parser.exit(1, f"Stopped: {error}\n")


if __name__ == "__main__":
    main()
