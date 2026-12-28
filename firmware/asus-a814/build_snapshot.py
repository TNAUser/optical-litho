#!/usr/bin/env python3
"""Build an A814 decoded image with the snapshot handler. This script never opens a device."""
import sys
from pathlib import Path

TABLE = 0x11796
DEFAULT_TARGET = 0x117F5
ENTRY = 0x1BD00
LOGICAL_ENTRY = 0xFD00
DEFAULT_HANDLER = 0x6687


class Program:
    def __init__(self):
        self.code = bytearray()
        self.labels = {}
        self.branches = []

    def emit(self, *raw):
        self.code.extend(raw)

    def label(self, name):
        self.labels[name] = len(self.code)

    def branch(self, label, *op):
        self.emit(*op, 0)
        self.branches.append((len(self.code) - 1, label))

    def dptr(self, address):
        self.emit(0x90, address >> 8, address & 0xFF)

    def read(self, address):
        self.dptr(address)
        self.emit(0xE0)  # MOVX A,@DPTR

    def finish(self):
        for offset, label in self.branches:
            distance = self.labels[label] - offset - 1
            if not -128 <= distance <= 127:
                raise ValueError(f"{label} is outside the relative branch range")
            self.code[offset] = distance & 255
        return bytes(self.code)


def snapshot_program():
    p = Program()
    p.emit(0xC0, 0xA8, 0xC0, 0xD0)  # Save IE and PSW
    p.read(0x8B77)
    p.branch("unsupported", 0xB4, 0xF1)
    p.read(0x8B78)
    p.branch("unsupported", 0xB4, 0xE0)
    p.read(0x8B79)
    p.branch("unsupported", 0x70)
    p.read(0x8B7F)
    p.branch("unsupported", 0xB4, 0x0C)  # Require 12-byte allocation.
    p.branch("capture", 0x80)
    p.label("unsupported")
    p.emit(0xD0, 0xD0, 0xD0, 0xA8)  # Restore PSW and IE
    p.dptr(DEFAULT_HANDLER)
    p.emit(0xE4, 0x02, 0x66, 0x87)  # CLR A; LJMP original default

    p.label("capture")
    p.emit(0xC2, 0xAF, 0xC0, 0xF0)  # CLR EA; PUSH B
    for reg in range(8):
        p.emit(0xE8 + reg, 0xC0, 0xE0)  # MOV A,Rn; PUSH ACC
    p.emit(0x75, 0xF0, 0)  # Flags = 0
    p.emit(0x7F, 3)  # bounded retries on a sector-address carry
    p.label("sector")
    p.read(0x564B)
    p.emit(0xFA, 0xA3, 0xE0, 0xFB, 0xA3, 0xE0, 0xFC)
    # Finish each pass through the LPP registers on the low byte, even
    # when an upper byte changes. Preserve the differences in R1.
    p.read(0x564B)
    p.emit(0x6A, 0xF9, 0xA3, 0xE0, 0x6B, 0x49, 0xF9)
    p.emit(0xA3, 0xE0, 0x6C, 0x49)
    p.branch("timer_init", 0x60)
    p.branch("sector", 0xDF)
    p.emit(0xD2, 0xF0)  # flags bit 0: sector unstable

    p.label("timer_init")
    p.emit(0x7F, 3)
    p.label("timer")
    p.read(0x4825)
    p.emit(0xFD, 0xA3, 0xE0, 0xFE)
    p.read(0x4825)
    p.emit(0x6D)
    p.branch("spindle", 0x60)
    p.branch("timer", 0xDF)
    p.emit(0xD2, 0xF1)  # flags bit 1: timer unstable

    p.label("spindle")
    p.read(0x51E1)
    p.emit(0xF8, 0xA3, 0xE0, 0xF9)  # raw FG high/low in R0/R1

    # Native USB FIFO helper writes the first two bytes from R5 and R3.
    p.emit(0xEB, 0xC0, 0xE0, 0xED, 0xC0, 0xE0)  # save R3/R5
    p.emit(0x7D, ord("A"), 0x7B, ord("8"), 0x7F, 12, 0x12, 0x3F, 0x77)
    p.emit(0xD0, 0xE0, 0xFD, 0xD0, 0xE0, 0xFB)
    p.dptr(0x47B1)
    for reg in (2, 3, 4, 5, 6, 0, 1):
        p.emit(0xE8 + reg, 0xF0)
    p.emit(0xE5, 0xF0, 0xF0, 0x74, 1, 0xF0, 0xE4, 0xF0)  # flags, version, reserved
    for reg in reversed(range(8)):
        p.emit(0xD0, 0xE0, 0xF8 + reg)
    p.emit(0xD0, 0xF0, 0xD0, 0xD0, 0xD0, 0xA8, 0x02, 0x66, 0x7E)  # Native completion
    return p.finish()


def main():
    if len(sys.argv) != 3:
        raise SystemExit("usage: build_snapshot.py ORIGINAL_DECODED PATCHED_DECODED")
    original, result = map(Path, sys.argv[1:])
    if original.resolve() == result.resolve() or result.exists():
        raise SystemExit("choose a new output file")
    raw = bytearray(original.read_bytes())
    if (len(raw) != 1_900_544 or raw[TABLE:TABLE+6] != bytes.fromhex("5bfc015ce802")
            or raw[DEFAULT_TARGET-2:DEFAULT_TARGET+2] != bytes.fromhex("00006687")):
        raise SystemExit("decoded A814 layout does not match the verified image")
    stub = snapshot_program()
    if raw[ENTRY:ENTRY+len(stub)] != bytes([255]) * len(stub):
        raise SystemExit("target code space is occupied")
    raw[DEFAULT_TARGET:DEFAULT_TARGET+2] = LOGICAL_ENTRY.to_bytes(2, "big")
    raw[ENTRY:ENTRY+len(stub)] = stub
    with result.open("xb") as f:
        f.write(raw)
    print(f"Patched decoded image: {len(stub)}-byte handler at 0x{LOGICAL_ENTRY:04x}")


if __name__ == "__main__":
    main()
