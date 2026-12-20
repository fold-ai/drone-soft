#!/usr/bin/env python3
"""Refuse Ultralytics / yolov8n.pt / smoke_e2.onnx at the engine builder."""
from __future__ import annotations

import runpy
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
mod = runpy.run_path(str(HERE / "build_tensorrt_engine.py"))
refuse = mod["refuse_ultralytics_name"]
argv_fn = mod["engine_build_argv"]


def main() -> int:
    assert refuse(Path("yolov8n.pt")) == "yolov8"
    assert refuse(Path("smoke_e2.onnx")) == "smoke_e2"
    assert refuse(Path("best_ultralytics.onnx")) == "ultralytics"
    assert refuse(Path("yolox_s_1280.onnx")) is None
    argv = argv_fn(onnx=Path("yolox_s_1280.onnx"), engine=Path("yolox_s_1280.fp16.engine"))
    assert "--shape" in argv and "1x3x1280x1280" in argv
    assert "--input-name" in argv and "images" in argv
    print("builder refuse: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
