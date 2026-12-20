#!/usr/bin/env python3
"""YOLOX alias: first-party `build_tensorrt_engine.py` with seeker 1280 defaults."""
from __future__ import annotations

import runpy
from pathlib import Path

if __name__ == "__main__":
    target = Path(__file__).with_name("build_tensorrt_engine.py")
    runpy.run_path(str(target), run_name="__main__")
