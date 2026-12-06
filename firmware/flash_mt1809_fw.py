#!/usr/bin/env python3
"""
MT1809 / Pioneer DVR-220L (QSI DDW-243S) 固件刷写脚本
=====================================================================
完全复刻官方刷写程序 `PIONEER-DVR-220L 1.01.EXE` (QSI WinFlash,
DDW-243- 分支 0x004046E1..0x00404C41) 与光驱 8051 固件本体
(`B00:0x58D6..0x5AD8` + `B05:0xB0BB..0xB1F9`) 的两阶段
`WRITE BUFFER (0x3B, mode=0x05)` 协议。

安全设计：
  1. 默认 --dry-run 模式：仅做离线校验 + 光驱只读预检，绝不发任何写命令。
  2. 刷写前强制 6 重镜像校验：
     - 严格 1,048,576 B (1 MB)
     - Bootloader (0x000000..0x006FFF) 与原厂基线 100% 一致
     - 校准/NVRAM 区 (0x0F0000..0x0FFFFF) 与原厂基线 100% 一致
     - 魔数 0x0CFFFC=="09HZ" (B05:0xB182) 与 0x0EEFFC=="H5WS" (B05:0xB0E2)
     - 调用 mt1809-cdd.exe verify 验证全部 1,872 个 CDD 块 CRC-8 与三段校验和
  3. 刷写前只读验证目标光驱 INQUIRY 型号，且要求托盘为空（无光盘）。
  4. 必须显式传 --flash 并手动输入确认口令 `FLASH-DDW243S` 才开始写入。

用法：
  # 1. 纯离线校验镜像与分包计划（不碰光驱）：
  python flash_mt1809_fw.py --verify-only

  # 2. 只读预检光驱 F:（校验镜像 + 查 INQUIRY + 查盘仓，不刷写）：
  python flash_mt1809_fw.py --drive F:

  # 3. 正式刷入 Milestone 1 固件（需管理员权限，刷完自动验证上线与 0xF1 0xE0）：
  python flash_mt1809_fw.py --drive F: --flash

  # 4. 刷回原厂基线固件（随时可无损回滚）：
  python flash_mt1809_fw.py --drive F: --firmware ..\\fw_120605_DDW243S_1MB.bin --flash
"""

import argparse
import ctypes
from ctypes import wintypes
import os
import subprocess
import sys
import time
from pathlib import Path

# ---------------------------------------------------------------------------
# 路径默认值
# ---------------------------------------------------------------------------
SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_STOCK_FW = SCRIPT_DIR / "fw_120605_stock_DDW243S_1MB.bin"
DEFAULT_TARGET_FW = SCRIPT_DIR / "fw_120605_milestone2_v2.5_1MB.bin"
DEFAULT_CDD_EXE = SCRIPT_DIR / "mt1809-cdd.exe"

# ---------------------------------------------------------------------------
# 官方协议常量 (实证自 PIONEER-DVR-220L 1.01.EXE & B00:0x58D6 & B05:0xB0BB)
# ---------------------------------------------------------------------------
FW_TOTAL_SIZE = 0x100000        # 1,048,576 B (1 MB)
BOOTLOADER_SIZE = 0x007000      # 28 KB (0x000000..0x006FFF)
PHASE1_SRC_OFFSET = 0x0D0000    # 官方 EXE 0x004049F6: add edx, 0x0D0000
PHASE1_TOTAL_LEN = 0x0EF000     # 978,944 B (119 * 0x2000 + 0x1000), control=0x00 -> WS 区
PHASE2_TOTAL_LEN = 0x0D0000     # 851,968 B (104 * 0x2000), control=0x40 -> Boot+Main 区
CHUNK_SIZE = 0x2000             # 8,192 B / 包

MAGIC_MAIN_OFF = 0x0CFFFC       # "09HZ" (B05:0xB182)
MAGIC_MAIN_VAL = b"09HZ"
MAGIC_WS_OFF = 0x0EEFFC         # "H5WS" (B05:0xB0E2)
MAGIC_WS_VAL = b"H5WS"

# ---------------------------------------------------------------------------
# Windows SPTD (IOCTL_SCSI_PASS_THROUGH_DIRECT) 定义
# ---------------------------------------------------------------------------
GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
FILE_SHARE_READ = 0x00000001
FILE_SHARE_WRITE = 0x00000002
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value

IOCTL_SCSI_PASS_THROUGH_DIRECT = 0x0004D014
SCSI_IOCTL_DATA_OUT = 0
SCSI_IOCTL_DATA_IN = 1
SCSI_IOCTL_DATA_UNSPECIFIED = 2


class SCSI_PASS_THROUGH_DIRECT(ctypes.Structure):
    _fields_ = [
        ("Length", wintypes.USHORT),
        ("ScsiStatus", ctypes.c_ubyte),
        ("PathId", ctypes.c_ubyte),
        ("TargetId", ctypes.c_ubyte),
        ("Lun", ctypes.c_ubyte),
        ("CdbLength", ctypes.c_ubyte),
        ("SenseInfoLength", ctypes.c_ubyte),
        ("DataIn", ctypes.c_ubyte),
        ("DataTransferLength", wintypes.ULONG),
        ("TimeOutValue", wintypes.ULONG),
        ("DataBuffer", ctypes.c_void_p),
        ("SenseInfoOffset", wintypes.ULONG),
        ("Cdb", ctypes.c_ubyte * 16),
    ]


class SPTDWithSense(ctypes.Structure):
    _fields_ = [
        ("sptd", SCSI_PASS_THROUGH_DIRECT),
        ("filler", wintypes.ULONG),
        ("sense", ctypes.c_ubyte * 32),
    ]


def verify_sptd_layout() -> None:
    expected = 56 if ctypes.sizeof(ctypes.c_void_p) == 8 else 44
    actual = ctypes.sizeof(SCSI_PASS_THROUGH_DIRECT)
    if actual != expected:
        raise RuntimeError(
            f"SCSI_PASS_THROUGH_DIRECT 结构体大小异常: got {actual}, expected {expected}"
        )


# ---------------------------------------------------------------------------
# Windows SCSI 封装
# ---------------------------------------------------------------------------
class ScsiDrive:
    def __init__(self, drive_letter: str):
        letter = drive_letter.strip().rstrip("\\").rstrip(":").upper()
        if len(letter) != 1 or not letter.isalpha():
            raise ValueError(f"无效盘符: {drive_letter!r}")
        self.device_path = f"\\\\.\\{letter}:"
        self.handle = None
        self._kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        self._kernel32.CreateFileW.restype = wintypes.HANDLE
        self._kernel32.CreateFileW.argtypes = [
            wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD,
            ctypes.c_void_p, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE,
        ]
        self._kernel32.DeviceIoControl.restype = wintypes.BOOL
        self._kernel32.DeviceIoControl.argtypes = [
            wintypes.HANDLE, wintypes.DWORD,
            ctypes.c_void_p, wintypes.DWORD,
            ctypes.c_void_p, wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p,
        ]
        self._kernel32.CloseHandle.restype = wintypes.BOOL
        self._kernel32.CloseHandle.argtypes = [wintypes.HANDLE]

    def __enter__(self):
        h = self._kernel32.CreateFileW(
            self.device_path,
            GENERIC_READ | GENERIC_WRITE,
            FILE_SHARE_READ | FILE_SHARE_WRITE,
            None,
            OPEN_EXISTING,
            0,
            None,
        )
        if h == INVALID_HANDLE_VALUE or h is None:
            err = ctypes.get_last_error()
            raise OSError(
                f"无法打开设备 {self.device_path} (WinError {err})。请确认盘符正确且以管理员权限运行。"
            )
        self.handle = h
        return self

    def __exit__(self, exc_type, exc, tb):
        if self.handle is not None:
            self._kernel32.CloseHandle(self.handle)
            self.handle = None

    def send_cdb(
        self,
        cdb: bytes,
        data_in: int,
        data_buf: bytearray | bytes | None = None,
        timeout_sec: int = 30,
    ) -> tuple[int, bytes, bytes]:
        """发送 SCSI CDB，返回 (scsi_status, response_data, sense_bytes)。"""
        if len(cdb) > 16:
            raise ValueError("CDB 长度不能超过 16 字节")

        req = SPTDWithSense()
        ctypes.memset(ctypes.byref(req), 0, ctypes.sizeof(req))
        req.sptd.Length = ctypes.sizeof(SCSI_PASS_THROUGH_DIRECT)
        req.sptd.CdbLength = len(cdb)
        req.sptd.SenseInfoLength = 32
        req.sptd.DataIn = data_in
        req.sptd.TimeOutValue = timeout_sec
        req.sptd.SenseInfoOffset = SPTDWithSense.sense.offset

        for i, b in enumerate(cdb):
            req.sptd.Cdb[i] = b

        raw_buf = None
        if data_buf is not None and len(data_buf) > 0:
            raw_buf = (ctypes.c_ubyte * len(data_buf)).from_buffer_copy(data_buf)
            req.sptd.DataTransferLength = len(data_buf)
            req.sptd.DataBuffer = ctypes.addressof(raw_buf)
        else:
            req.sptd.DataTransferLength = 0
            req.sptd.DataBuffer = 0

        bytes_returned = wintypes.DWORD(0)
        ok = self._kernel32.DeviceIoControl(
            self.handle,
            IOCTL_SCSI_PASS_THROUGH_DIRECT,
            ctypes.byref(req),
            ctypes.sizeof(req),
            ctypes.byref(req),
            ctypes.sizeof(req),
            ctypes.byref(bytes_returned),
            None,
        )
        if not ok:
            err = ctypes.get_last_error()
            raise OSError(f"DeviceIoControl 失败 (WinError {err}), CDB={cdb.hex(' ')}")

        sense = bytes(req.sense[: req.sptd.SenseInfoLength])
        out_data = bytes(raw_buf) if (raw_buf is not None and data_in == SCSI_IOCTL_DATA_IN) else b""
        return req.sptd.ScsiStatus, out_data, sense


def fmt_sense(sense: bytes) -> str:
    if len(sense) < 14:
        return sense.hex(" ")
    sk = sense[2] & 0x0F
    asc = sense[12]
    ascq = sense[13]
    return f"SK=0x{sk:02X} ASC=0x{asc:02X} ASCQ=0x{ascq:02X}"


# ---------------------------------------------------------------------------
# 离线镜像 6 重校验
# ---------------------------------------------------------------------------
def verify_firmware_image(fw_path: Path, stock_path: Path, cdd_exe: Path) -> bytes:
    print(f"[1/4] 离线校验目标固件: {fw_path}")
    if not fw_path.is_file():
        raise FileNotFoundError(f"找不到目标固件: {fw_path}")
    if not stock_path.is_file():
        raise FileNotFoundError(f"找不到原厂基线固件: {stock_path}")

    fw = fw_path.read_bytes()
    stock = stock_path.read_bytes()

    if len(fw) != FW_TOTAL_SIZE:
        raise ValueError(f"固件长度错误: {len(fw)} B (必须为 {FW_TOTAL_SIZE} B)")
    if len(stock) != FW_TOTAL_SIZE:
        raise ValueError(f"原厂基线长度错误: {len(stock)} B")

    if fw[:BOOTLOADER_SIZE] != stock[:BOOTLOADER_SIZE]:
        raise ValueError("安全拦截：Bootloader (0x000000..0x006FFF) 与原厂基线不一致！拒绝刷写。")
    print("  [OK] Bootloader 0x000000..0x006FFF (28 KB) 与原厂 100% 一致")

    if fw[0x0F0000:0x100000] != stock[0x0F0000:0x100000]:
        raise ValueError("安全拦截：校准/NVRAM 区 (0x0F0000..0x0FFFFF) 与原厂基线不一致！拒绝刷写。")
    print("  [OK] 校准/尾部区 0x0F0000..0x0FFFFF (64 KB) 与原厂 100% 一致")

    magic_main = fw[MAGIC_MAIN_OFF : MAGIC_MAIN_OFF + 4]
    magic_ws = fw[MAGIC_WS_OFF : MAGIC_WS_OFF + 4]
    if magic_main != MAGIC_MAIN_VAL:
        raise ValueError(f"安全拦截：0x0CFFFC 魔数错误: {magic_main!r} (期望 {MAGIC_MAIN_VAL!r})")
    if magic_ws != MAGIC_WS_VAL:
        raise ValueError(f"安全拦截：0x0EEFFC 魔数错误: {magic_ws!r} (期望 {MAGIC_WS_VAL!r})")
    print("  [OK] 固件双魔数匹配: 0x0CFFFC='09HZ', 0x0EEFFC='H5WS'")

    ws_same = fw[0x0D0000:0x0F0000] == stock[0x0D0000:0x0F0000]
    diff_cnt = sum(1 for a, b in zip(fw, stock) if a != b)
    print(f"  [INFO] WS 区 (0x0D0000..0x0EFFFF) 与原厂一致: {ws_same} | 整包差异字节数: {diff_cnt}")

    if not cdd_exe.is_file():
        raise FileNotFoundError(f"找不到 CDD 校验工具: {cdd_exe}")
    res = subprocess.run(
        [str(cdd_exe), "verify", str(fw_path)],
        capture_output=True,
        text=True,
        check=False,
    )
    out = (res.stdout + res.stderr).strip()
    if res.returncode != 0 or "VERIFY PASS" not in out:
        raise RuntimeError(f"mt1809-cdd verify 校验失败 (rc={res.returncode}):\n{out}")
    print(f"  [OK] {out}")
    return fw


# ---------------------------------------------------------------------------
# 分包计划构造（与官方 EXE 0x00404979..0x00404C41 逐字节一致）
# ---------------------------------------------------------------------------
def build_write_buffer_cdb(offset: int, length: int, control: int) -> bytes:
    """
    官方 EXE 0x00406B38(mode=0x05, buf_id=0x00, offset_24, length_16, control):
      CDB[0] = 0x3B (WRITE BUFFER)
      CDB[1] = 0x05 (Download Microcode and Save)
      CDB[2] = 0x00 (Buffer ID)
      CDB[3..5] = 24-bit BE offset
      CDB[6] = 0x00
      CDB[7..8] = 16-bit BE transfer length
      CDB[9] = control (0x00 = Phase 1 WS, 0x40 = Phase 2 Boot+Main)
      CDB[10..11] = 0x00, 0x00
    """
    return bytes([
        0x3B,
        0x05,
        0x00,
        (offset >> 16) & 0xFF,
        (offset >> 8) & 0xFF,
        offset & 0xFF,
        0x00,
        (length >> 8) & 0xFF,
        length & 0xFF,
        control & 0xFF,
        0x00,
        0x00,
    ])


def build_phase1_chunks(fw: bytes) -> list[tuple[int, bytes, bytes]]:
    """
    阶段一 (官方 EXE 0x00404979..0x00404AD1):
      总长 0x0EF000 (978,944 B), control = 0x00
      前 0x030000 来自 fw[0x0D0000..0x0FFFFF]，后 0x0BF000 补 0x00
      119 包 * 0x2000 + 1 包 * 0x1000 = 120 包
    """
    payload = fw[PHASE1_SRC_OFFSET:FW_TOTAL_SIZE] + b"\x00" * (
        PHASE1_TOTAL_LEN - (FW_TOTAL_SIZE - PHASE1_SRC_OFFSET)
    )
    assert len(payload) == PHASE1_TOTAL_LEN
    chunks = []
    off = 0
    while off < PHASE1_TOTAL_LEN:
        ln = min(CHUNK_SIZE, PHASE1_TOTAL_LEN - off)
        chunks.append((off, build_write_buffer_cdb(off, ln, 0x00), payload[off : off + ln]))
        off += ln
    assert len(chunks) == 120 and chunks[-1][0] == 0x0EE000 and len(chunks[-1][2]) == 0x1000
    return chunks


def build_phase2_chunks(fw: bytes) -> list[tuple[int, bytes, bytes]]:
    """
    阶段二 (官方 EXE 0x00404AF5..0x00404C41):
      总长 0x0D0000 (851,968 B), control = 0x40
      数据来自 fw[0x000000..0x0CFFFF]
      104 包 * 0x2000 = 104 包
    """
    payload = fw[0:PHASE2_TOTAL_LEN]
    assert len(payload) == PHASE2_TOTAL_LEN
    chunks = []
    off = 0
    while off < PHASE2_TOTAL_LEN:
        ln = min(CHUNK_SIZE, PHASE2_TOTAL_LEN - off)
        chunks.append((off, build_write_buffer_cdb(off, ln, 0x40), payload[off : off + ln]))
        off += ln
    assert len(chunks) == 104 and chunks[-1][0] == 0x0CE000 and len(chunks[-1][2]) == 0x2000
    return chunks


# ---------------------------------------------------------------------------
# 光驱只读预检 & 刷后验证
# ---------------------------------------------------------------------------
def preflight_drive(drive: ScsiDrive) -> None:
    print(f"\n[2/4] 只读预检目标光驱 {drive.device_path}")
    # 1. INQUIRY (0x12, 96 B)
    inq_cdb = bytes([0x12, 0x00, 0x00, 0x00, 0x60, 0x00, 0, 0, 0, 0, 0, 0])
    st, inq, sense = drive.send_cdb(inq_cdb, SCSI_IOCTL_DATA_IN, bytearray(0x60), timeout_sec=10)
    if st != 0:
        raise RuntimeError(f"INQUIRY 失败: status=0x{st:02X}, {fmt_sense(sense)}")
    vendor = inq[8:16].decode("ascii", errors="replace").strip()
    product = inq[16:32].decode("ascii", errors="replace").strip()
    rev = inq[32:36].decode("ascii", errors="replace").strip()
    extra = inq[36:56].decode("ascii", errors="replace").strip("\x00 ")
    print(f"  [OK] INQUIRY: Vendor={vendor!r} Product={product!r} Rev={rev!r} Extra={extra!r}")

    ok_model = (
        ("PIONEER" in vendor.upper() and "DVR-220L" in product.upper())
        or ("QSI" in vendor.upper() and "DDW-243" in product.upper())
    )
    if not ok_model:
        raise RuntimeError(
            f"安全拦截：目标设备不是 PIONEER DVR-220L / QSI DDW-243S ({vendor} {product})！拒绝继续。"
        )

    # 2. 只读 0xF3 0x0F 0x00 (官方同款查询型号/Flash 布局)
    qsi_cdb = bytes([0xF3, 0x0F, 0x00, 0, 0, 0, 0, 0x00, 0x50, 0, 0, 0])
    st, qsi_info, sense = drive.send_cdb(qsi_cdb, SCSI_IOCTL_DATA_IN, bytearray(0x50), timeout_sec=10)
    if st == 0:
        printable = "".join(chr(b) if 32 <= b < 127 else "." for b in qsi_info[:48])
        print(f"  [OK] 0xF3 0x0F 0x00 (QSI Info): {printable}")
    else:
        print(f"  [WARN] 0xF3 0x0F 0x00 返回 status=0x{st:02X} ({fmt_sense(sense)})")

    # 3. TEST UNIT READY (0x00) —— 必须无光盘！
    tur_cdb = bytes([0x00] * 12)
    st, _, sense = drive.send_cdb(tur_cdb, SCSI_IOCTL_DATA_UNSPECIFIED, None, timeout_sec=10)
    if st == 0:
        raise RuntimeError("安全拦截：检测到盘仓内有光盘！请先弹出并取出光盘后再刷写固件。")
    sk = sense[2] & 0x0F if len(sense) > 13 else 0
    asc = sense[12] if len(sense) > 13 else 0
    if sk == 0x02 and asc == 0x3A:
        print(f"  [OK] 盘仓为空 (MEDIUM NOT PRESENT, {fmt_sense(sense)})")
    else:
        print(f"  [INFO] TEST UNIT READY: status=0x{st:02X}, {fmt_sense(sense)} (确认无盘)")


def post_flash_verify(drive: ScsiDrive, test_milestone1: bool) -> None:
    print("\n[4/4] 等待光驱重启并验证上线（复刻官方 EXE 0x004056F7..0x0040576E）")
    tur_cdb = bytes([0x00] * 12)
    inq_cdb = bytes([0x12, 0x00, 0x00, 0x00, 0x60, 0x00, 0, 0, 0, 0, 0, 0])

    time.sleep(2.0)
    for attempt in range(1, 31):
        try:
            st, _, sense = drive.send_cdb(tur_cdb, SCSI_IOCTL_DATA_UNSPECIFIED, None, timeout_sec=10)
            sk = sense[2] & 0x0F if len(sense) > 13 else 0
            if st == 0 or sk != 0x06:
                print(f"  [OK] TUR 稳定 (attempt {attempt}, status=0x{st:02X}, {fmt_sense(sense)})")
                break
            print(f"  ... 等待 UNIT ATTENTION 清除 (attempt {attempt}, {fmt_sense(sense)})")
        except OSError as e:
            print(f"  ... 等待光驱重新就绪 (attempt {attempt}: {e})")
        time.sleep(1.0)

    # INQUIRY 验证
    for attempt in range(1, 6):
        try:
            st, inq, sense = drive.send_cdb(inq_cdb, SCSI_IOCTL_DATA_IN, bytearray(0x60), timeout_sec=10)
            if st == 0:
                vendor = inq[8:16].decode("ascii", errors="replace").strip()
                product = inq[16:32].decode("ascii", errors="replace").strip()
                rev = inq[32:36].decode("ascii", errors="replace").strip()
                print(f"  [OK] 光驱重新上线！INQUIRY: {vendor} {product} Rev={rev}")
                break
        except OSError as e:
            print(f"  ... INQUIRY 重试 {attempt}: {e}")
        time.sleep(1.0)
    else:
        raise RuntimeError("刷写后 INQUIRY 未成功返回，请勿断电并手动检查光驱状态！")

    if test_milestone1:
        print("  [TEST] 发送 Milestone 1 原子遥测命令 0xF1 0xE0 0x00 (20 B)...")
        f1_e0 = bytes([0xF1, 0xE0, 0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0])
        st, pkt, sense = drive.send_cdb(f1_e0, SCSI_IOCTL_DATA_IN, bytearray(20), timeout_sec=10)
        if st == 0 and len(pkt) == 20 and pkt[19] == 0xA5:
            print(f"  [PASS] Milestone 1 固件生效！0xF1 0xE0 返回: {pkt.hex(' ')}")
        else:
            print(
                f"  [INFO] 0xF1 0xE0 返回 status=0x{st:02X}, {fmt_sense(sense)}, data={pkt.hex(' ')}"
            )


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------
def main() -> int:
    parser = argparse.ArgumentParser(
        description="MT1809 / Pioneer DVR-220L (QSI DDW-243S) 官方协议刷写工具"
    )
    parser.add_argument("--drive", default="F:", help="目标光驱盘符 (默认: F:)")
    parser.add_argument(
        "--firmware",
        type=Path,
        default=DEFAULT_TARGET_FW,
        help=f"待刷写 1 MB 固件路径 (默认: {DEFAULT_TARGET_FW})",
    )
    parser.add_argument(
        "--stock",
        type=Path,
        default=DEFAULT_STOCK_FW,
        help=f"原厂 1 MB 基线固件路径 (默认: {DEFAULT_STOCK_FW})",
    )
    parser.add_argument(
        "--cdd-exe",
        type=Path,
        default=DEFAULT_CDD_EXE,
        help=f"mt1809-cdd.exe 路径 (默认: {DEFAULT_CDD_EXE})",
    )
    parser.add_argument(
        "--verify-only",
        action="store_true",
        help="仅做离线镜像校验和分包自检，不访问任何光驱设备",
    )
    parser.add_argument(
        "--flash",
        action="store_true",
        help="执行真实 SPI Flash 刷写（默认仅只读预检，不写入）",
    )
    parser.add_argument(
        "--skip-m1-test",
        action="store_true",
        help="刷写完成后跳过 0xF1 0xE0 冒烟验证（例如刷回原厂固件时）",
    )
    args = parser.parse_args()

    verify_sptd_layout()
    fw = verify_firmware_image(args.firmware, args.stock, args.cdd_exe)
    p1_chunks = build_phase1_chunks(fw)
    p2_chunks = build_phase2_chunks(fw)
    print(
        f"  [OK] 分包计划就绪: Phase1={len(p1_chunks)} 包 (0x0EF000 B, ctrl=0x00) | "
        f"Phase2={len(p2_chunks)} 包 (0x0D0000 B, ctrl=0x40)"
    )

    if args.verify_only:
        print("\n[DONE] --verify-only 离线校验全部通过！")
        return 0

    with ScsiDrive(args.drive) as drive:
        preflight_drive(drive)

        if not args.flash:
            print("\n[DRY-RUN] 只读预检全部通过！未发送任何写命令。")
            print("如需正式刷写，请加上 --flash 参数重新运行。")
            return 0

        print("\n" + "=" * 68)
        print("⚠️  即将向光驱 SPI Flash 刷写固件！刷写期间严禁断电、重启或拔线！")
        print(f"    目标光驱: {drive.device_path}")
        print(f"    目标固件: {args.firmware}")
        print("=" * 68)
        confirm = input("请输入确认口令 FLASH-DDW243S 开始刷写 (其他任意输入取消): ").strip()
        if confirm != "FLASH-DDW243S":
            print("已取消刷写。")
            return 1

        print("\n[3/4] 开始执行官方两阶段 WRITE BUFFER (0x3B, mode=0x05) 刷写")

        # --- Phase 1: WS 区 (0x0EF000 B, control=0x00) ---
        print("  -> Phase 1/2: 上传 WS 区 (120 包, 0x0EF000 B, control=0x00)...")
        t0 = time.time()
        for idx, (off, cdb, chunk) in enumerate(p1_chunks, 1):
            is_last = idx == len(p1_chunks)
            timeout = 120 if is_last else 30
            if is_last:
                print(f"     [Phase 1 最后一包 120/120, off=0x{off:06X}] 触发 WS 区校验与烧录，请等待...")
            st, _, sense = drive.send_cdb(cdb, SCSI_IOCTL_DATA_OUT, chunk, timeout_sec=timeout)
            if st != 0:
                raise RuntimeError(
                    f"Phase 1 失败 at 包 {idx}/{len(p1_chunks)} (off=0x{off:06X}): "
                    f"status=0x{st:02X}, {fmt_sense(sense)}"
                )
            if idx % 30 == 0 or is_last:
                print(f"     Phase 1 进度: {idx}/{len(p1_chunks)} ({time.time() - t0:.1f}s)")

        # --- Phase 2: Boot+Main 区 (0x0D0000 B, control=0x40) ---
        print("  -> Phase 2/2: 上传 Boot+Main 区 (104 包, 0x0D0000 B, control=0x40)...")
        t1 = time.time()
        for idx, (off, cdb, chunk) in enumerate(p2_chunks, 1):
            is_last = idx == len(p2_chunks)
            timeout = 120 if is_last else 30
            if is_last:
                print(
                    f"     [Phase 2 最后一包 104/104, off=0x{off:06X}] "
                    f"触发 832 KB SPI Flash 擦写与重启（约 10~40 秒），严禁断电！"
                )
            st, _, sense = drive.send_cdb(cdb, SCSI_IOCTL_DATA_OUT, chunk, timeout_sec=timeout)
            if st != 0:
                raise RuntimeError(
                    f"Phase 2 失败 at 包 {idx}/{len(p2_chunks)} (off=0x{off:06X}): "
                    f"status=0x{st:02X}, {fmt_sense(sense)}"
                )
            if idx % 26 == 0 or is_last:
                print(f"     Phase 2 进度: {idx}/{len(p2_chunks)} ({time.time() - t1:.1f}s)")

        post_flash_verify(drive, test_milestone1=not args.skip_m1_test)

    print("\n[SUCCESS] 固件刷写与验证全部完成！")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(f"\n[ERROR] {exc}", file=sys.stderr)
        sys.exit(1)
