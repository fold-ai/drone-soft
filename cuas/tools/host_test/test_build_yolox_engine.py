#!/usr/bin/env python3
"""Refuse-path checks for tools/build_yolox_engine.py (no trtexec required)."""
from __future__ import annotations

import platform
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "tools" / "build_yolox_engine.py"


def run(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(SCRIPT), *args],
        capture_output=True,
        text=True,
        check=False,
    )


def main() -> int:
    r = run("--onnx", "yolo11s.onnx", "--engine", "/tmp/x.engine", "--allow-x86-sil")
    assert r.returncode == 3, r.stdout + r.stderr
    assert "Ultralytics" in r.stdout, r.stdout

    if platform.machine().lower() not in {"aarch64", "arm64"}:
        r = run("--onnx", "yolox_s.onnx", "--engine", "/tmp/x.engine")
        assert r.returncode == 2, r.stdout + r.stderr
        assert "aarch64" in r.stdout, r.stdout

    r = run("--onnx", "yolox_s.pt", "--engine", "/tmp/x.engine", "--allow-x86-sil")
    assert r.returncode == 3, r.stdout + r.stderr
    assert "ONNX" in r.stdout, r.stdout
    print("build_yolox_engine refuse paths ok")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
