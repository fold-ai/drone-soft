#!/usr/bin/env python3
"""Build a TensorRT FP16 engine from a Megvii YOLOX ONNX on the target Jetson.

Not Ultralytics. NMS stays in cuas_vision C++ (never baked into the engine).
Engines are not portable: build on the Orin that will run them. An x86 engine is
SIL-only and must not be copied to Jetson.

Usage (Orin, JetPack TensorRT already installed):

  python3 tools/build_yolox_engine.py --onnx yolox_s_1280.onnx --engine yolox_s_1280.fp16.engine
"""
from __future__ import annotations

import argparse
import hashlib
import json
import platform
import shutil
import subprocess
from datetime import datetime, timezone
from pathlib import Path


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def refuse_ultralytics_name(onnx: Path) -> str | None:
    name = onnx.name.lower()
    for token in ("yolov8", "yolo11", "yolo26", "yolo12", "ultralytics"):
        if token in name:
            return token
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--onnx", type=Path, required=True)
    parser.add_argument("--engine", type=Path, required=True)
    parser.add_argument("--imgsz", type=int, default=1280)
    parser.add_argument("--input-name", default="images")
    parser.add_argument("--workspace-mib", type=int, default=4096)
    parser.add_argument("--trtexec", type=Path, default=None)
    parser.add_argument("--force", action="store_true")
    parser.add_argument("--allow-x86-sil", action="store_true",
                        help="Build an x86 engine for SIL only. Never ship to Orin.")
    parser.add_argument("--meta", type=Path, default=None)
    args = parser.parse_args()

    machine = platform.machine().lower()
    aarch = machine in {"aarch64", "arm64"}
    if platform.system() != "Linux":
        print(f"REFUSED: TensorRT engine must be built on Linux; found {platform.system()}/{machine}")
        return 2
    if not aarch and not args.allow_x86_sil:
        print("REFUSED: ship engines are Linux/aarch64 (Orin). For SIL x86 pass --allow-x86-sil")
        return 2
    if args.onnx.suffix.lower() != ".onnx":
        print("REFUSED: input must be ONNX (portable). Do not pass a .pt / Ultralytics checkpoint")
        return 3
    banned = refuse_ultralytics_name(args.onnx)
    if banned:
        print(f"REFUSED: filename looks like Ultralytics ({banned}). Export Megvii YOLOX ONNX.")
        return 3
    if not args.onnx.is_file() or args.onnx.stat().st_size < 1024:
        print(f"REFUSED: missing or implausibly small ONNX: {args.onnx}")
        return 3
    if args.engine.exists() and not args.force:
        print(f"REFUSED: engine already exists; use --force to replace: {args.engine}")
        return 4
    if args.imgsz < 640:
        print("REFUSED: seeker imgsz must be >= 640 (program default 1280)")
        return 5
    if args.workspace_mib < 128:
        print("REFUSED: --workspace-mib must be at least 128")
        return 6

    candidates = [
        args.trtexec,
        Path("/usr/src/tensorrt/bin/trtexec"),
        Path(shutil.which("trtexec")) if shutil.which("trtexec") else None,
    ]
    trtexec = next((path for path in candidates if path and path.is_file()), None)
    if trtexec is None:
        print("REFUSED: trtexec not found (install JetPack TensorRT)")
        return 7

    args.engine.parent.mkdir(parents=True, exist_ok=True)
    meta_path = args.meta or args.engine.with_suffix(args.engine.suffix + ".json")
    log_path = args.engine.with_suffix(args.engine.suffix + ".build.log")
    shape = f"1x3x{args.imgsz}x{args.imgsz}"
    # FP16 weights. Do NOT add EfficientNMS / BatchedNMS plugins — NMS is in cuas_vision.
    command = [
        str(trtexec),
        f"--onnx={args.onnx.resolve()}",
        f"--saveEngine={args.engine.resolve()}",
        "--fp16",
        f"--memPoolSize=workspace:{args.workspace_mib}MiB",
        f"--shapes={args.input_name}:{shape}",
    ]

    version = subprocess.run(
        [str(trtexec), "--version"], capture_output=True, text=True, check=False
    )
    with log_path.open("w", encoding="utf-8") as log:
        log.write(" ".join(command) + "\n")
        completed = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=False)
    if completed.returncode != 0 or not args.engine.is_file() or args.engine.stat().st_size < 1024:
        print(f"FAILED: trtexec exit={completed.returncode}; inspect {log_path}")
        return 8

    payload = {
        "schema_version": 1,
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "host": {"system": platform.system(), "machine": machine, "release": platform.release()},
        "trtexec": str(trtexec),
        "trtexec_version": (version.stdout + version.stderr).strip(),
        "precision": "fp16",
        "imgsz": args.imgsz,
        "nms": "cpu_cuas_vision",
        "detector": "yolox",
        "license": "Apache-2.0",
        "ultralytics": False,
        "sil_x86": (not aarch),
        "shippable": aarch,
        "onnx": {"path": str(args.onnx.resolve()), "sha256": sha256(args.onnx)},
        "engine": {"path": str(args.engine.resolve()), "sha256": sha256(args.engine)},
        "shape": {"input": args.input_name, "value": shape},
        "validation_status": "BUILT_NOT_BENCHMARKED",
    }
    meta_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(payload, indent=2))
    print(f"wrote {args.engine}, {meta_path}, and {log_path}")
    if not aarch:
        print("WARNING: x86 SIL engine — do not copy this .engine to Jetson")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
