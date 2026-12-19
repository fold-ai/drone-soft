#!/usr/bin/env python3
"""Build and attest a TensorRT engine on the target Jetson.

First-party wrapper copied from drone-soft `tools/build_tensorrt_engine.py`.
Fail-closed: Linux/aarch64, ONNX input, trtexec --fp16. Never downloads a model.
Never imports Ultralytics. NMS stays in cuas_vision C++.

Seeker default shape is 1x3x1280x1280 (YOLOX Apache-2.0). Do not pass
yolov8n.pt / smoke_e2.onnx.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import platform
import shutil
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


DEFAULT_INPUT_NAME = "images"
DEFAULT_SHAPE = "1x3x1280x1280"
EXPORT_KIND = "cuas_yolox_onnx_export"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def refuse_ultralytics_name(onnx: Path) -> str | None:
    name = onnx.name.lower()
    for token in ("yolov8", "yolo11", "yolo26", "yolo12", "ultralytics", "smoke_e2"):
        if token in name:
            return token
    return None


def load_export_sidecar(path: Path) -> dict[str, Any]:
    """JSON written by ``export_yolox_onnx.py``. Refuse Ultralytics sidecars."""
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("export sidecar is not a JSON object")
    if data.get("ultralytics") is True:
        raise ValueError("sidecar marks ultralytics=true")
    kind = str(data.get("kind") or "")
    detector = str(data.get("detector") or "").lower()
    if kind and kind != EXPORT_KIND:
        raise ValueError(f"sidecar kind {kind!r} is not {EXPORT_KIND}")
    if "yolox" not in detector:
        raise ValueError(f"sidecar detector {detector!r} is not YOLOX")
    if data.get("nms") not in {None, "cpu_cuas_vision"}:
        raise ValueError("sidecar NMS must stay in cuas_vision C++")
    return data


def engine_build_argv(
    *,
    onnx: Path,
    engine: Path,
    input_name: str = DEFAULT_INPUT_NAME,
    shape: str = DEFAULT_SHAPE,
    workspace_mib: int = 4096,
    allow_x86_sil: bool = False,
    force: bool = False,
    meta: Path | None = None,
    from_export: Path | None = None,
    trtexec: Path | None = None,
    script: Path | None = None,
) -> list[str]:
    """Argv for this builder. Used by export_yolox_onnx.py so the two stay wired."""
    script = script or Path(__file__).resolve()
    argv = [
        sys.executable,
        str(script),
        "--onnx",
        str(onnx),
        "--engine",
        str(engine),
        "--input-name",
        input_name,
        "--shape",
        shape,
        "--workspace-mib",
        str(workspace_mib),
    ]
    if from_export is not None:
        argv.extend(["--from-export", str(from_export)])
    if allow_x86_sil:
        argv.append("--allow-x86-sil")
    if force:
        argv.append("--force")
    if meta is not None:
        argv.extend(["--meta", str(meta)])
    if trtexec is not None:
        argv.extend(["--trtexec", str(trtexec)])
    return argv


def apply_export_sidecar(
    args: argparse.Namespace, sidecar: dict[str, Any], sidecar_path: Path
) -> str | None:
    """Fill onnx / IO names from the YOLOX export sidecar. Returns a refuse token or None."""
    onnx_info = sidecar.get("onnx")
    sidecar_onnx = None
    if isinstance(onnx_info, dict):
        sidecar_onnx = onnx_info.get("path")
    elif isinstance(onnx_info, str):
        sidecar_onnx = onnx_info
    if args.onnx is None:
        if not sidecar_onnx:
            raise ValueError("sidecar missing onnx.path")
        onnx_path = Path(str(sidecar_onnx))
        if not onnx_path.is_absolute():
            onnx_path = (sidecar_path.parent / onnx_path).resolve()
        args.onnx = onnx_path
    if args.engine is None:
        engine_hint = sidecar.get("engine")
        args.engine = Path(str(engine_hint)) if engine_hint else args.onnx.with_suffix(".fp16.engine")
    if args.input_name == DEFAULT_INPUT_NAME and sidecar.get("input_name"):
        args.input_name = str(sidecar["input_name"])
    if args.shape == DEFAULT_SHAPE and sidecar.get("shape"):
        args.shape = str(sidecar["shape"])
    return refuse_ultralytics_name(args.onnx)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--onnx", type=Path, default=None)
    parser.add_argument("--engine", type=Path, default=None)
    parser.add_argument("--from-export", type=Path, default=None,
                        help="JSON sidecar from cuas/tools/export_yolox_onnx.py")
    parser.add_argument("--input-name", default=DEFAULT_INPUT_NAME)
    parser.add_argument("--shape", default=DEFAULT_SHAPE, help="example: 1x3x1280x1280")
    parser.add_argument("--workspace-mib", type=int, default=4096)
    parser.add_argument("--trtexec", type=Path, default=None)
    parser.add_argument("--force", action="store_true")
    parser.add_argument("--allow-x86-sil", action="store_true",
                        help="SIL only. Never ship an x86 .engine to Orin.")
    parser.add_argument("--meta", type=Path, default=None)
    args = parser.parse_args()

    export_sidecar_path = None
    if args.from_export is not None:
        try:
            sidecar = load_export_sidecar(args.from_export)
            banned_side = apply_export_sidecar(args, sidecar, args.from_export)
        except (OSError, json.JSONDecodeError, ValueError) as exc:
            print(f"REFUSED: bad --from-export sidecar: {exc}")
            return 3
        if banned_side:
            print(f"REFUSED: sidecar ONNX looks like Ultralytics ({banned_side}). "
                  "Export Megvii YOLOX ONNX.")
            return 3
        export_sidecar_path = str(args.from_export.resolve())

    if args.onnx is None or args.engine is None:
        print("REFUSED: --onnx and --engine required (or a YOLOX --from-export sidecar)")
        return 3

    machine = platform.machine().lower()
    aarch = machine in {"aarch64", "arm64"}
    if platform.system() != "Linux" or (not aarch and not args.allow_x86_sil):
        print(f"REFUSED: TensorRT engine must be built on Linux/aarch64; found {platform.system()}/{machine}")
        return 2
    if args.onnx.suffix.lower() != ".onnx":
        print("REFUSED: input must be ONNX (portable). Do not pass a .pt / Ultralytics checkpoint")
        return 3
    banned = refuse_ultralytics_name(args.onnx)
    if banned:
        print(f"REFUSED: filename looks like Ultralytics ({banned}). Export Megvii YOLOX ONNX.")
        return 3
    if not args.onnx.is_file() or args.onnx.stat().st_size < 1024:
        print(f"REFUSED: missing or implausibly small ONNX file: {args.onnx}")
        return 3
    if args.engine.exists() and not args.force:
        print(f"REFUSED: engine already exists; use --force to replace: {args.engine}")
        return 4
    if bool(args.input_name) != bool(args.shape):
        print("REFUSED: --input-name and --shape must be supplied together")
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
        print("REFUSED: trtexec not found")
        return 7

    args.engine.parent.mkdir(parents=True, exist_ok=True)
    meta_path = args.meta or args.engine.with_suffix(args.engine.suffix + ".json")
    log_path = args.engine.with_suffix(args.engine.suffix + ".build.log")
    command = [
        str(trtexec),
        f"--onnx={args.onnx.resolve()}",
        f"--saveEngine={args.engine.resolve()}",
        "--fp16",
        f"--memPoolSize=workspace:{args.workspace_mib}MiB",
    ]
    if args.input_name and args.shape:
        command.append(f"--shapes={args.input_name}:{args.shape}")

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
        "detector": "yolox",
        "nms": "cpu_cuas_vision",
        "ultralytics": False,
        "sil_x86": (not aarch),
        "onnx": {"path": str(args.onnx.resolve()), "sha256": sha256(args.onnx)},
        "engine": {"path": str(args.engine.resolve()), "sha256": sha256(args.engine)},
        "shape": (
            {"input": args.input_name, "value": args.shape}
            if args.input_name and args.shape
            else "network_default"
        ),
        "flight_control_access": False,
        "validation_status": "BUILT_NOT_BENCHMARKED",
        "from_export": export_sidecar_path,
    }
    meta_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(payload, indent=2))
    print(f"wrote {args.engine}, {meta_path}, and {log_path}")
    if not aarch:
        print("WARNING: x86 SIL engine — do not copy this .engine to Jetson")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
