#!/usr/bin/env python3
"""Zero-dependency local HTTP/SSE bridge between the HTML Web UI and `litho-core.exe`.

Only exposes:
  - GET /api/drives      : List optical drives on Windows
  - GET /api/info        : Read basic drive & blank disc information (`litho-core info`)
  - GET /api/calibrate   : Stream zero-burn blank disc calibration progress & final 3-param JSON via SSE
"""
from __future__ import annotations

import argparse
import ctypes
import json
import os
import re
import subprocess
import sys
import tempfile
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

APP_DIR = Path(__file__).resolve().parent
REPO_ROOT = APP_DIR.parent.parent

ANCHOR_LINE_RE = re.compile(
    r"LBA=(0x[0-9A-Fa-f]+)\s*\|\s*n=\s*([0-9]+)\s*\|\s*([0-9.]+)s\s*"
    r"\(\s*([0-9.]+)\s*rev\s*@\s*([0-9.]+)\s*RPM\)\s*\|\s*S=\s*([0-9.]+)\s*\|\s*"
    r"theta=\s*([0-9.-]+)\s*deg\s*\(R=([0-9.]+)\)\s*\|\s*res=\s*([+-]?[0-9.]+)\s*deg(.*)"
)


def find_litho_core() -> Path:
    candidates = [
        APP_DIR / "litho-core.exe",
        APP_DIR.parent / "litho-core.exe",
        REPO_ROOT / "target" / "release" / "litho-core.exe",
        REPO_ROOT / "target" / "debug" / "litho-core.exe",
        Path("litho-core.exe"),
    ]
    for p in candidates:
        if p.is_file():
            return p
    raise FileNotFoundError(
        "litho-core.exe not found. Please build it first with: cargo build --release --bin litho-core"
    )


def list_optical_drives() -> list[str]:
    drives: list[str] = []
    if os.name == "nt":
        drive_cdrom = 5
        get_drive_type = ctypes.windll.kernel32.GetDriveTypeW
        for code in range(ord("A"), ord("Z") + 1):
            letter = chr(code)
            if get_drive_type(f"{letter}:\\") == drive_cdrom:
                drives.append(letter)
    return drives


def sanitize_drive(raw: str) -> str:
    cleaned = raw.strip().rstrip(":\\/")
    if len(cleaned) == 1 and cleaned.isalpha():
        return cleaned.upper()
    raise ValueError(f"Invalid drive letter: {raw!r}")


def parse_info_output(text: str) -> dict[str, str]:
    info: dict[str, str] = {}
    for line in text.splitlines():
        if ":" in line:
            k, v = line.split(":", 1)
            key = k.strip().lower().replace(" ", "_")
            if key in ("drive", "firmware", "profile", "discstate", "media_id"):
                info[key] = v.strip()
    return info


class LithoUiHandler(BaseHTTPRequestHandler):
    core_path: Path = Path("litho-core.exe")

    def log_message(self, fmt: str, *args) -> None:
        # Keep console output concise
        sys.stderr.write(f"[web-ui] {self.address_string()} - {fmt % args}\n")

    def _send_json(self, payload: dict, status: int = HTTPStatus.OK) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _send_sse(self, event: str, data: dict) -> None:
        msg = f"event: {event}\ndata: {json.dumps(data, ensure_ascii=False)}\n\n".encode("utf-8")
        self.wfile.write(msg)
        self.wfile.flush()

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        if parsed.path in ("/", "/index.html"):
            html_path = APP_DIR / "index.html"
            data = html_path.read_bytes()
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return

        if parsed.path == "/api/drives":
            self._send_json({"drives": list_optical_drives(), "core": str(self.core_path)})
            return

        if parsed.path == "/api/info":
            qs = parse_qs(parsed.query)
            try:
                drive = sanitize_drive(qs.get("drive", [""])[0])
            except ValueError as exc:
                self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
                return

            proc = subprocess.run(
                [str(self.core_path), "info", drive],
                capture_output=True,
                text=True,
                encoding="utf-8",
                errors="replace",
                timeout=20,
            )
            if proc.returncode != 0:
                err = (proc.stderr or proc.stdout).strip() or f"Exit code {proc.returncode}"
                self._send_json({"ok": False, "error": err}, HTTPStatus.INTERNAL_SERVER_ERROR)
                return

            parsed_info = parse_info_output(proc.stdout)
            custom_fw = "custom" in parsed_info.get("firmware", "").lower()
            self._send_json(
                {
                    "ok": True,
                    "drive": drive,
                    "custom_firmware": custom_fw,
                    "info": parsed_info,
                }
            )
            return

        if parsed.path == "/api/calibrate":
            qs = parse_qs(parsed.query)
            try:
                drive = sanitize_drive(qs.get("drive", [""])[0])
                anchors = int(qs.get("anchors", ["40"])[0])
                window_s = float(qs.get("window", ["3.0"])[0])
                sampler = qs.get("sampler", ["auto"])[0].strip().lower()
                if sampler not in ("auto", "dram", "legacy"):
                    raise ValueError("sampler must be one of: auto, dram, legacy")
                fit_order_raw = qs.get("fit_order", [""])[0].strip()
                if fit_order_raw:
                    fit_order = int(fit_order_raw)
                    if fit_order not in (2, 3, 5):
                        raise ValueError("fit_order must be one of: 2, 3, 5")
                else:
                    fit_order = 3
                if not (4 <= anchors <= 120):
                    raise ValueError("anchors must be between 4 and 120")
                if not (0.1 <= window_s <= 10.0):
                    raise ValueError("window must be between 0.1 and 10.0 seconds")
            except ValueError as exc:
                self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
                return

            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()

            with tempfile.TemporaryDirectory(prefix="litho_ui_") as tmpdir:
                rep_path = Path(tmpdir) / "report.json"
                dis_path = Path(tmpdir) / "preset.json"
                cmd = [
                    str(self.core_path),
                    "calibrate",
                    drive,
                    "--mode",
                    "blank",
                    "--sampler",
                    sampler,
                    "--anchors",
                    str(anchors),
                    "--window",
                    f"{window_s:.2f}",
                    "--fit-order",
                    str(fit_order),
                    "--out",
                    str(rep_path),
                    "--export-dis",
                    str(dis_path),
                ]
                self._send_sse(
                    "start",
                    {
                        "drive": drive,
                        "sampler": sampler,
                        "fit_order": fit_order,
                        "anchors": anchors,
                        "window_s": window_s,
                    },
                )

                proc = subprocess.Popen(
                    cmd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    encoding="utf-8",
                    errors="replace",
                    bufsize=1,
                )
                done_anchors = 0
                raw_lines: list[str] = []
                assert proc.stdout is not None
                try:
                    for line in proc.stdout:
                        s = line.rstrip()
                        raw_lines.append(s)
                        m = ANCHOR_LINE_RE.search(s)
                        if m:
                            done_anchors += 1
                            self._send_sse(
                                "progress",
                                {
                                    "done": done_anchors,
                                    "total": anchors,
                                    "lba": m.group(1),
                                    "rpm": float(m.group(5)),
                                    "coherence_r": float(m.group(8)),
                                    "residual_deg": float(m.group(9)),
                                    "outlier": "OUTLIER" in m.group(10),
                                },
                            )
                        elif s.strip():
                            self._send_sse("log", {"line": s})
                except (BrokenPipeError, ConnectionResetError):
                    proc.terminate()
                    return

                rc = proc.wait()
                if rc != 0 or not dis_path.is_file() or not rep_path.is_file():
                    self._send_sse(
                        "error",
                        {"message": "\n".join(raw_lines[-8:]) or f"litho-core exited with code {rc}"},
                    )
                    return

                report = json.loads(rep_path.read_text(encoding="utf-8"))
                preset = json.loads(dis_path.read_text(encoding="utf-8"))
                self._send_sse(
                    "complete",
                    {
                        "preset": preset,
                        "summary": {
                            "media_id": report.get("media_id", ""),
                            "fit_order": fit_order,
                            "s0": report["model"]["s0"],
                            "k": report["model"]["k"],
                            "phase_rms_deg": report.get("phase_rms_deg", 0.0),
                            "inlier_count": report.get("inlier_count", 0),
                            "rejected_count": report.get("rejected_count", 0),
                            "warnings": report.get("warnings", []),
                        },
                    },
                )
            return

        self.send_error(HTTPStatus.NOT_FOUND, "Not Found")


def main() -> int:
    parser = argparse.ArgumentParser(description="optical-litho HTML Web UI local server")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=18090, help="Bind port (default: 18090)")
    parser.add_argument("--core", default="", help="Optional path to litho-core.exe")
    parser.add_argument("--no-browser", action="store_true", help="Do not open browser automatically")
    args = parser.parse_args()

    core = Path(args.core) if args.core else find_litho_core()
    if not core.is_file():
        print(f"Error: litho-core binary not found at {core}", file=sys.stderr)
        return 1

    LithoUiHandler.core_path = core
    server = ThreadingHTTPServer((args.host, args.port), LithoUiHandler)
    url = f"http://{args.host}:{args.port}/"
    print(f"optical-litho Web UI running at {url}")
    print(f"Using litho-core: {core}")
    print("Press Ctrl+C to stop.")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
