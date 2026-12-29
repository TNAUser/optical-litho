"""Regression tests for the Linux installer using a simulated SCSI device."""
import unittest
from unittest.mock import patch

from install import AsusBoot, BOOT, BOOT_END, COMMIT, FirmwareError, READ_CHUNK, ROM_SIZE, WINDOW, install


class BootMock(AsusBoot):
    def __init__(self):
        self.flash = bytes(range(256)) * (ROM_SIZE // 256)
        self.ram = bytearray(WINDOW + 0x1000)
        self.high = 0
        self.descriptor = (0, 0, 0)
        self.last = 0
        self.pointer = 0
        self.commits = 0
        self.pointer_writes = []
        self.bad_latch = False
        self.mode = 0

    def wait_post_commit(self):
        pass

    def _send(self, cdb, receive=0, payload=b"", timeout=3000):
        op, sub = cdb[:2]
        if op == 0x12:
            return bytes(8) + BOOT
        if op == 0xF1:
            address = int.from_bytes(cdb[4:6], "big")
            if sub == 1:
                self.pointer_writes.append((address, cdb[-1]))
                if address == 0x034D:
                    self.high = cdb[-1]
                elif address == 0x4093:
                    self.pointer = 0x3800 | cdb[-1]
                return b""
            if 0x82BD <= address < 0x82C9:
                data = b"".join(word.to_bytes(4, "big") for word in self.descriptor)
                value = data[address - 0x82BD]
            elif 0x035B <= address < 0x035F:
                offset = 0x3F000 if self.bad_latch else self.last
                value = offset.to_bytes(4, "big")[address - 0x035B]
            else:
                value = {0x034D: self.high, 0x4098: self.ram[self.pointer],
                         0x48A0: self.mode}.get(address, 0)
            return bytes(3) + bytes((value,))
        offset = int.from_bytes(cdb[3:6], "big")
        if (op, sub) == (0x3B, 6):
            self.last = offset
            self.ram[offset:offset+len(payload)] = payload
            return b""
        if cdb == COMMIT:
            self.commits += 1
            self.mode = 1
            self.high = 0xD9
            self.flash = self.flash[:BOOT_END] + self.ram[:WINDOW] + self.flash[BOOT_END+WINDOW:]
            return b""
        if (op, sub) == (0x3C, 6):
            self.descriptor = (offset, self.high << 24, receive)
            if not self.high:
                self.ram[:receive] = self.flash[offset:offset+receive]
            return bytes(self.ram[:receive])
        if (op, sub) == (0x3C, 2):
            return bytes(self.ram[offset:offset+receive])
        raise AssertionError(f"Unexpected packet {cdb.hex(' ')}")


class InstallerTests(unittest.TestCase):
    def test_reads_real_flash_after_zeroing_stale_read_destination(self):
        drive = BootMock()
        stock = drive.flash
        staging = bytes((0xF4,)) * WINDOW
        patched = stock[:BOOT_END] + staging + stock[BOOT_END+WINDOW:]
        with patch("install.qualified_images", return_value=staging):
            self.assertEqual(install(drive, stock, patched), patched)
        self.assertEqual(drive.commits, 1)
        self.assertIn((0x034D, 0), drive.pointer_writes)
        self.assertEqual(drive.read_descriptor(), (ROM_SIZE-READ_CHUNK, 0, READ_CHUNK))

    def test_rejects_bad_mode_latch_before_commit(self):
        drive = BootMock()
        stock = drive.flash
        drive.bad_latch = True
        with patch("install.qualified_images", return_value=bytes(WINDOW)):
            with self.assertRaisesRegex(FirmwareError, "mode 1 check failed"):
                install(drive, stock, stock)
        self.assertEqual(drive.commits, 0)


if __name__ == "__main__":
    unittest.main()
