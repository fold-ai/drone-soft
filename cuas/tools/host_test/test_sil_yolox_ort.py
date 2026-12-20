#!/usr/bin/env python3
"""onnxruntime SIL backend tests.

Refuse Ultralytics / yolov8n.pt without needing torch. When onnxruntime is
installed, run a tiny constant-output YOLOX ONNX. When a real Megvii export
exists, check decode-in-graph shape ``[1, 33600, 85]`` at 1280.
"""
from __future__ import annotations

import importlib.util
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / "tools"
SIL = TOOLS / "sil_yolox_ort.py"
DECODE = TOOLS / "yolox_decode.py"
EXPORT = TOOLS / "export_yolox_onnx.py"


def load(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def run_sil(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(SIL), *args],
        capture_output=True,
        text=True,
        check=False,
    )


def test_source_never_imports_ultralytics() -> None:
    for path in (SIL, DECODE, EXPORT):
        text = path.read_text(encoding="utf-8")
        for needle in ("import ultralytics", "from ultralytics"):
            assert needle not in text, f"{path}: {needle}"
    sil = SIL.read_text(encoding="utf-8")
    assert "onnxruntime" in sil
    assert "yolov8n.pt" in sil  # refuse only


def test_refuse_yolov8_names() -> None:
    r = run_sil("--onnx", "yolov8n.pt", "--dummy")
    assert r.returncode == 3, r.stdout + r.stderr
    assert "Ultralytics" in r.stdout
    r = run_sil("--onnx", "yolov8n.onnx", "--dummy")
    assert r.returncode == 3, r.stdout + r.stderr
    r = run_sil("--onnx", "best_yolo11s.onnx", "--dummy")
    assert r.returncode == 3, r.stdout + r.stderr
    r = run_sil("--onnx", "smoke_e2.onnx", "--dummy")
    assert r.returncode == 3, r.stdout + r.stderr
    r = run_sil("--write-fixture", "yolov8n.onnx")
    assert r.returncode == 3, r.stdout + r.stderr


def test_python_decode_matches_cpp_contract() -> None:
    decode = load(DECODE, "cuas_yolox_decode")
    lb = decode.make_letterbox(1920, 1080, 1280, decode.LetterboxStyle.TopLeft)
    assert lb.resized_w == 1280
    assert lb.resized_h == 720
    assert lb.pad_x == 0.0
    assert lb.pad_y == 0.0
    row = [100.0, 80.0, 20.0, 10.0, 0.9, 0.95]
    t = decode.yolox_tensor_from_shape(row, [1, 6])
    cfg = decode.YoloxConfig(imgsz=1280, class_layout=decode.YoloxClassLayout.Program)
    dets = decode.decode_yolox(t, decode.make_letterbox(1280, 1280, 1280), cfg)
    assert len(dets) == 1
    assert abs(dets[0].u - 100.0) < 0.6
    assert abs(dets[0].score - 0.9 * 0.95) < 1e-4
    assert dets[0].class_id == 1  # Uas


def _have_ort() -> bool:
    try:
        import onnx  # noqa: F401
        import onnxruntime  # noqa: F401
        import numpy  # noqa: F401
    except ImportError:
        return False
    return True


def test_ort_constant_fixture(tmp_path: Path | None = None) -> None:
    if not _have_ort():
        print("note: onnxruntime not installed; skipped constant-fixture infer")
        return
    work = tmp_path or Path("/tmp/cuas_yolox_ort_sil")
    work.mkdir(parents=True, exist_ok=True)
    onnx_path = work / "yolox_sil_const.onnx"
    r = run_sil("--write-fixture", str(onnx_path), "--imgsz", "32")
    assert r.returncode == 0, r.stdout + r.stderr
    assert onnx_path.is_file()
    r = run_sil(
        "--onnx",
        str(onnx_path),
        "--dummy",
        "--class-layout",
        "program",
        "--letterbox-style",
        "topleft",
        "--input-scale",
        "1.0",
        "--conf",
        "0.25",
    )
    assert r.returncode == 0, r.stdout + r.stderr
    payload = json.loads(r.stdout)
    assert payload["backend"] == "yolox_ort"
    assert payload["ultralytics"] is False
    assert payload["output_shape"] == [1, 1, 6]
    assert payload["imgsz"] == 32
    assert len(payload["detections"]) == 1
    det = payload["detections"][0]
    assert abs(det["u"] - 16.0) < 0.6
    assert abs(det["v"] - 16.0) < 0.6
    assert abs(det["w"] - 8.0) < 0.6
    assert det["class_id"] == 1
    assert det["score"] > 0.8


def _real_onnx() -> Path | None:
    env = os.environ.get("CUAS_YOLOX_ONNX")
    candidates = []
    if env:
        candidates.append(Path(env))
    candidates.extend(
        [
            Path("/tmp/yolox_s_1280.onnx"),
            Path.home() / ".cache" / "cuas" / "yolox" / "yolox_s_1280.onnx",
        ]
    )
    for p in candidates:
        if p.is_file() and p.stat().st_size > 1024 * 1024:
            return p
    return None


def test_real_megvii_export_shape() -> None:
    onnx_path = _real_onnx()
    if onnx_path is None or not _have_ort():
        print("note: real YOLOX-S ONNX not present; skipped 1280 shape check")
        return
    r = run_sil("--onnx", str(onnx_path), "--inspect")
    assert r.returncode == 0, r.stdout + r.stderr
    inspect = json.loads(r.stdout)
    assert inspect["nms_ops"] == []
    ins = inspect["inputs"][0]
    assert ins["name"] == "images"
    assert ins["shape"] == [1, 3, 1280, 1280]
    outs = inspect["outputs"][0]["shape"]
    # decode-in-graph: [1, 33600, 85] = P3/P4/P5 at 1280, 80 COCO classes.
    assert 33600 in outs, outs
    assert 85 in outs, outs
    r = run_sil("--onnx", str(onnx_path), "--dummy", "--class-layout", "coco", "--conf", "0.9")
    assert r.returncode == 0, r.stdout + r.stderr
    payload = json.loads(r.stdout)
    assert payload["backend"] == "yolox_ort"
    assert payload["output_shape"][1:] in ([33600, 85], [85, 33600]) or (
        payload["output_shape"] == [1, 33600, 85] or payload["output_shape"] == [1, 85, 33600]
    )


def main() -> int:
    test_source_never_imports_ultralytics()
    test_refuse_yolov8_names()
    test_python_decode_matches_cpp_contract()
    test_ort_constant_fixture()
    test_real_megvii_export_shape()
    print("sil_yolox_ort refuse + onnxruntime SIL: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
