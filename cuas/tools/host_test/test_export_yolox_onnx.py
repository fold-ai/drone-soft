#!/usr/bin/env python3
"""Refuse-path and builder-wiring checks for YOLOX-S ONNX export.

No torch, no Megvii YOLOX, no TensorRT, no yolov8n.pt required.
"""
from __future__ import annotations

import importlib.util
import json
import platform
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / "tools"
EXPORT = TOOLS / "export_yolox_onnx.py"
BUILDER = TOOLS / "build_tensorrt_engine.py"


def load(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def run_export(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(EXPORT), *args],
        capture_output=True,
        text=True,
        check=False,
    )


def run_builder(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(BUILDER), *args],
        capture_output=True,
        text=True,
        check=False,
    )


def test_source_never_imports_ultralytics() -> None:
    text = EXPORT.read_text(encoding="utf-8")
    for needle in ("import ultralytics", "from ultralytics"):
        assert needle not in text, needle
    assert "yolov8n.pt" in text  # mentioned only as a refuse
    assert "dynamo=False" in text  # Megvii tracing exporter, not onnxscript
    builder = BUILDER.read_text(encoding="utf-8")
    assert "import ultralytics" not in builder
    assert "from ultralytics" not in builder


def test_refuse_yolov8n_pt() -> None:
    r = run_export("--ckpt", "yolov8n.pt", "--out", "yolox_s_1280.onnx")
    assert r.returncode == 3, r.stdout + r.stderr
    assert "Ultralytics" in r.stdout
    assert "yolov8" in r.stdout.lower()


def test_refuse_yolo11_and_smoke() -> None:
    r = run_export("--ckpt", "best_yolo11s.pt", "--out", "yolox_s_1280.onnx")
    assert r.returncode == 3, r.stdout + r.stderr
    r = run_export("--ckpt", "smoke_e2.onnx", "--out", "yolox_s_1280.onnx")
    assert r.returncode == 3, r.stdout + r.stderr
    r = run_export("--out", "yolov8n.onnx", "--print-plan")
    assert r.returncode == 3, r.stdout + r.stderr


def test_print_plan_wires_builder() -> None:
    r = run_export("--print-plan", "--out", "/tmp/cuas_yolox_s_1280.onnx")
    assert r.returncode == 0, r.stdout + r.stderr
    payload = json.loads(r.stdout)
    assert payload["kind"] == "cuas_yolox_onnx_export"
    assert payload["detector"] == "yolox-s"
    assert payload["license"] == "Apache-2.0"
    assert payload["ultralytics"] is False
    assert payload["decode_in_inference"] is True
    assert payload["nms"] == "cpu_cuas_vision"
    assert payload["imgsz"] == 1280
    assert payload["input_name"] == "images"
    assert payload["shape"] == "1x3x1280x1280"
    assert payload["letterbox"] == "topleft"
    assert payload["input_scale"] == 1.0
    command = payload["builder"]["command"]
    assert any("build_tensorrt_engine.py" in str(part) for part in command)
    assert "--onnx" in command
    assert "--shape" in command
    assert "1x3x1280x1280" in command
    assert "--input-name" in command
    assert "images" in command


def test_program_layout_needs_three_classes() -> None:
    r = run_export("--print-plan", "--class-layout", "program")
    assert r.returncode == 3, r.stdout + r.stderr
    r = run_export("--print-plan", "--class-layout", "program", "--num-classes", "3")
    assert r.returncode == 0, r.stdout + r.stderr
    payload = json.loads(r.stdout)
    assert payload["class_layout"] == "program"
    assert payload["num_classes"] == 3


def test_raw_head_refused() -> None:
    r = run_export("--print-plan", "--raw-head")
    assert r.returncode == 3, r.stdout + r.stderr
    r = run_export("--print-plan", "--raw-head", "--allow-raw-head")
    assert r.returncode == 0, r.stdout + r.stderr
    payload = json.loads(r.stdout)
    assert payload["decode_in_inference"] is False


def test_builder_from_export_sidecar(tmp_path: Path | None = None) -> None:
    work = tmp_path or Path("/tmp/cuas_yolox_export_test")
    work.mkdir(parents=True, exist_ok=True)
    onnx = work / "yolox_s_1280.onnx"
    onnx.write_bytes(b"x" * 2048)
    sidecar = work / "yolox_s_1280.onnx.json"
    sidecar.write_text(
        json.dumps(
            {
                "schema_version": 1,
                "kind": "cuas_yolox_onnx_export",
                "detector": "yolox-s",
                "ultralytics": False,
                "nms": "cpu_cuas_vision",
                "input_name": "images",
                "shape": "1x3x1280x1280",
                "onnx": {"path": str(onnx), "sha256": "deadbeef"},
            }
        )
        + "\n",
        encoding="utf-8",
    )
    r = run_builder("--from-export", str(sidecar))
    if platform.machine().lower() not in {"aarch64", "arm64"}:
        assert r.returncode == 2, r.stdout + r.stderr
        assert "aarch64" in r.stdout
    r = run_builder("--from-export", str(sidecar), "--allow-x86-sil")
    # Fake ONNX is large enough; next gate is missing trtexec (7) or existing engine.
    assert r.returncode in {4, 7, 8}, r.stdout + r.stderr
    assert "Ultralytics" not in r.stdout


def test_builder_refuses_ultralytics_sidecar(tmp_path: Path | None = None) -> None:
    work = tmp_path or Path("/tmp/cuas_yolox_export_bad")
    work.mkdir(parents=True, exist_ok=True)
    sidecar = work / "bad.json"
    sidecar.write_text(
        json.dumps({"kind": "cuas_yolox_onnx_export", "detector": "yolox-s", "ultralytics": True})
        + "\n",
        encoding="utf-8",
    )
    r = run_builder("--from-export", str(sidecar), "--allow-x86-sil")
    assert r.returncode == 3, r.stdout + r.stderr
    assert "ultralytics" in r.stdout.lower()


def test_engine_build_argv_matches_defaults() -> None:
    builder = load(BUILDER, "cuas_build_tensorrt_engine")
    argv = builder.engine_build_argv(
        onnx=Path("/tmp/yolox_s_1280.onnx"),
        engine=Path("/opt/cuas/yolox_s_1280.fp16.engine"),
    )
    assert argv[1].endswith("build_tensorrt_engine.py")
    assert argv[argv.index("--shape") + 1] == "1x3x1280x1280"
    assert argv[argv.index("--input-name") + 1] == "images"


def test_refuse_checkpoint_helper(tmp_path: Path | None = None) -> None:
    builder = load(BUILDER, "cuas_build_tensorrt_engine")
    export = load(EXPORT, "cuas_export_yolox_onnx")
    assert export.refuse_checkpoint(Path("yolov8n.pt"), builder) == "yolov8"
    assert export.refuse_checkpoint(Path("yolox_s.pth"), builder) is None
    work = tmp_path or Path("/tmp/cuas_yolox_zip")
    work.mkdir(parents=True, exist_ok=True)
    fake = work / "best.pt"
    import zipfile

    with zipfile.ZipFile(fake, "w") as zf:
        zf.writestr("ultralytics/nn/tasks.py", "nope")
    assert export.looks_like_ultralytics_archive(fake) == "ultralytics"
    assert export.refuse_checkpoint(fake, builder) in {"ultralytics", "ultralytics-style .pt"}


def main() -> int:
    test_source_never_imports_ultralytics()
    test_refuse_yolov8n_pt()
    test_refuse_yolo11_and_smoke()
    test_print_plan_wires_builder()
    test_program_layout_needs_three_classes()
    test_raw_head_refused()
    test_builder_from_export_sidecar()
    test_builder_refuses_ultralytics_sidecar()
    test_engine_build_argv_matches_defaults()
    test_refuse_checkpoint_helper()
    print("export_yolox_onnx refuse + builder wiring: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
