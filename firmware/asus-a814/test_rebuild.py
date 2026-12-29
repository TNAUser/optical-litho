"""Reproduce the qualified snapshot from a private stock dump, entirely offline."""
import hashlib
from pathlib import Path
import subprocess
import sys
import tempfile

from install import PATCH_SHA256, STOCK_SHA256

HERE = Path(__file__).resolve().parent


def check_digest(path, expected):
    actual = hashlib.sha256(path.read_bytes()).hexdigest()
    if actual != expected:
        raise SystemExit(f"Unexpected {path.name} SHA-256 {actual}")
    print(f"{path.name} SHA-256 {actual}", flush=True)


def main():
    if len(sys.argv) != 2:
        raise SystemExit("usage: test_rebuild.py STOCK_DUMP")
    stock = Path(sys.argv[1]).resolve()
    check_digest(stock, STOCK_SHA256)
    codec = ["cargo", "run", "--locked", "--manifest-path", HERE / "cdd/Cargo.toml", "--"]
    with tempfile.TemporaryDirectory() as tmp:
        raw, edited, snapshot = (Path(tmp) / name for name in ("raw", "edited", "snapshot"))
        subprocess.run([*codec, "--decode", stock, raw], check=True)
        subprocess.run([sys.executable, HERE / "build_snapshot.py", raw, edited], check=True)
        subprocess.run([sys.executable, HERE / "test_snapshot.py", edited], check=True)
        subprocess.run([*codec, "--fixed-snapshot-layout", stock, edited, snapshot], check=True)
        check_digest(snapshot, PATCH_SHA256)


if __name__ == "__main__":
    main()
