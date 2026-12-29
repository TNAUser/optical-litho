#!/usr/bin/env python3
"""Exercise the actual A814 switch, new handler, and stock FIFO helper offline."""
import sys
from pathlib import Path


class Mcu:
    def __init__(self, rom, subcommand, interrupt_enable=0x85):
        self.rom = rom
        self.pc = 0x578F
        self.direct = bytearray(256)
        self.ram = bytearray(256)
        self.direct[0x81] = 0x41  # stack pointer
        self.direct[0xA8] = interrupt_enable
        self.direct[0xD0] = 0x98  # carry set, register bank 3
        self.irqs = interrupt_enable
        self.regs_before = bytes(range(0x10, 0x18))
        self.ram[24:32] = self.regs_before
        self.direct[0xF0] = 0x65
        self.mmio = {0x8B77: 0xF1, 0x8B78: subcommand, 0x8B79: 0, 0x8B7F: 12,
                     0x564B: 0x13, 0x564C: 0x00, 0x564D: 0x20, 0x4825: 0x52,
                     0x4826: 0x34, 0x51E1: 0x95, 0x51E2: 0xAC, 0x47D7: 0xBF}
        self.read_sequence = {}
        self.writes = []
        self.lpp_reads = []
        self.steps = 0

    def get_a(self):
        return self.direct[0xE0]

    def set_a(self, value):
        self.direct[0xE0] = value & 255

    def get_c(self):
        return bool(self.direct[0xD0] & 0x80)

    def set_c(self, value):
        self.direct[0xD0] = (self.direct[0xD0] & 0x7F) | (0x80 if value else 0)

    def reg(self, index):
        return (self.direct[0xD0] & 0x18) + index

    def address(self):
        return self.direct[0x82] | self.direct[0x83] << 8

    def set_address(self, address):
        self.direct[0x82:0x84] = address.to_bytes(2, "little")

    def code(self, address):
        return self.rom[address if address < 0x4000 else address + 0xC000]

    def fetch(self):
        value = self.code(self.pc)
        self.pc += 1
        return value

    def fetch_word(self):
        return self.fetch() << 8 | self.fetch()

    def push(self, value):
        self.direct[0x81] += 1
        self.ram[self.direct[0x81]] = value

    def pop(self):
        value = self.ram[self.direct[0x81]]
        self.direct[0x81] -= 1
        return value

    def rel(self, condition):
        distance = self.fetch()
        if condition:
            self.pc += distance if distance < 128 else distance - 256

    def mmio_read(self, address):
        if 0x564B <= address <= 0x564D:
            self.lpp_reads.append(address)
        if address in (0x564B, 0x564C, 0x564D, 0x4825, 0x4826, 0x51E1, 0x51E2):
            assert not self.direct[0xA8] & 0x80, "sampling ran with interrupts enabled"
        sequence = self.read_sequence.get(address)
        return sequence.pop(0) if sequence else self.mmio[address]

    def step(self):
        op = self.fetch()
        if op == 0x02:  # LJMP
            self.pc = self.fetch_word()
        elif op == 0x12:  # LCALL
            target = self.fetch_word()
            self.push(self.pc & 255)
            self.push(self.pc >> 8)
            self.pc = target
        elif op == 0x22:  # RET
            self.pc = self.pop() << 8 | self.pop()
        elif op == 0x90:
            self.set_address(self.fetch_word())
        elif op == 0xA3:
            self.set_address(self.address() + 1)
        elif op == 0x93:
            self.set_a(self.code(self.address() + self.get_a()))
        elif op == 0x73:
            self.pc = self.address() + self.get_a()
        elif op == 0xE0:
            self.set_a(self.mmio_read(self.address()))
        elif op == 0xF0:
            assert self.address() in (0x47D7, 0x47D6, 0x47AF, 0x47B1)
            self.writes.append((self.address(), self.get_a()))
            self.mmio[self.address()] = self.get_a()
        elif op == 0xE4:
            self.set_a(0)
        elif op == 0x74:
            self.set_a(self.fetch())
        elif op == 0x75:
            addr = self.fetch()
            self.direct[addr] = self.fetch()
        elif op == 0xE5:
            self.set_a(self.direct[self.fetch()])
        elif op == 0xF5:
            self.direct[self.fetch()] = self.get_a()
        elif 0x78 <= op <= 0x7F:
            self.ram[self.reg(op & 7)] = self.fetch()
        elif 0x88 <= op <= 0x8F:
            self.direct[self.fetch()] = self.ram[self.reg(op & 7)]
        elif 0xE8 <= op <= 0xEF:
            self.set_a(self.ram[self.reg(op & 7)])
        elif 0xF8 <= op <= 0xFF:
            self.ram[self.reg(op & 7)] = self.get_a()
        elif op == 0x49:
            self.set_a(self.get_a() | self.ram[self.reg(1)])
        elif 0x68 <= op <= 0x6F:
            self.set_a(self.get_a() ^ self.ram[self.reg(op & 7)])
        elif 0xD8 <= op <= 0xDF:
            reg = self.reg(op & 7)
            self.ram[reg] = (self.ram[reg] - 1) & 255
            self.rel(self.ram[reg] != 0)
        elif op == 0x54:
            self.set_a(self.get_a() & self.fetch())
        elif op == 0xB4:
            imm = self.fetch()
            self.set_c(self.get_a() < imm)
            self.rel(self.get_a() != imm)
        elif op == 0x60:
            self.rel(self.get_a() == 0)
        elif op == 0x70:
            self.rel(self.get_a() != 0)
        elif op == 0x80:
            self.rel(True)
        elif op == 0xC0:
            self.push(self.direct[self.fetch()])
        elif op == 0xD0:
            addr = self.fetch()
            self.direct[addr] = self.pop()
        elif op in (0xC2, 0xD2):
            bit = self.fetch()
            byte = (bit & 0xF8) if bit >= 128 else (bit >> 3) + 32
            mask = 1 << (bit & 7)
            if op == 0xD2:
                self.direct[byte] |= mask
            else:
                self.direct[byte] &= ~mask
        else:
            raise AssertionError(f"unmodeled opcode {op:02x} at {self.pc - 1:04x}")

    def run(self, stop):
        # Enter the original F1 handler as a normally called firmware routine.
        self.push(0xFE)
        self.push(0x3E)
        while self.pc not in stop:
            self.steps += 1
            assert self.steps < 600
            self.step()
        return self.pc


def main():
    rom = Path(sys.argv[1]).read_bytes()
    for subcommand, stop in [(0x01, 0x5BFC), (0x02, 0x5CE8), (0x06, 0x5EE8), (0xFF, 0x6536), (0x55, 0x6687)]:
        mcu = Mcu(rom, subcommand)
        assert mcu.run({stop}) == stop
        assert not mcu.writes
    for where in (0x8B77, 0x8B79, 0x8B7F):
        mcu = Mcu(rom, 0xE0)
        mcu.mmio[where] ^= 1
        assert mcu.run({0x6687}) == 0x6687
        assert not mcu.writes

    # A transition in any byte must finish the triplet and retry. Only
    # the second, stable pair may supply the response.
    triplet = [0x564B, 0x564C, 0x564D]
    for address in triplet:
        mcu = Mcu(rom, 0xE0)
        stable = mcu.mmio[address]
        mcu.read_sequence[address] = [stable ^ 0x10, stable]
        assert mcu.run({0x3EFE}) == 0x3EFE
        assert mcu.lpp_reads == triplet * 4
        payload = bytes(v for a, v in mcu.writes if a == 0x47B1)
        assert payload == b"A8" + bytes.fromhex("130020523495ac000100")

    for ie in (0x85, 0x05):
        for flags in range(4):
            mcu = Mcu(rom, 0xE0, ie)
            if flags & 1:
                mcu.read_sequence[0x564C] = [0x00, 0x01] * 3
            if flags & 2:
                mcu.read_sequence[0x4825] = [0x52, 0x53] * 3
            assert mcu.run({0x3EFE}) == 0x3EFE
            assert mcu.lpp_reads == triplet * (6 if flags & 1 else 2)
            assert mcu.direct[0x81] == 0x41, "unbalanced stack"
            assert mcu.direct[0xA8] == ie
            assert mcu.direct[0xD0] == 0x98
            assert mcu.direct[0xF0] == 0x65
            assert mcu.ram[25:32] == mcu.regs_before[1:], "saved registers were modified"
            assert mcu.mmio[0x47D6] == 12
            payload = bytes(v for a, v in mcu.writes if a == 0x47B1)
            assert payload == b"A8" + bytes.fromhex("130020523495ac") + bytes((flags, 1, 0))
            assert mcu.direct[0x2C] & (1 << 6), "native completion was not signaled"
    print("Offline tests passed: native dispatch and fallback, snapshot, timer retry, FIFO, and IRQ restoration.")


if __name__ == "__main__":
    main()
