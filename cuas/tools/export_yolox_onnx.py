#!/usr/bin/env python3
"""Export Megvii YOLOX-S (Apache-2.0) to static ONNX for the interceptor seeker.

Never imports Ultralytics. Never copies vision/yolov8n.pt. NMS is not in the
graph — cuas_vision C++ owns NMS. Decode-in-graph so the TensorRT output is
``cx,cy,w,h,obj,cls…`` (what ``decode_yolox`` consumes).

Default seeker contract: YOLOX-S, imgsz=1280, input name ``images``,
shape ``1x3x1280x1280``, opset 17, static batch 1.

  python3 cuas/tools/export_yolox_onnx.py --ckpt yolox_s.pth \\
      --out /tmp/yolox_s_1280.onnx

  # On the Orin that flies (not x86):
  python3 cuas/tools/build_tensorrt_engine.py \\
      --from-export /tmp/yolox_s_1280.onnx.json
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import sys
import zipfile
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


TOOLS = Path(__file__).resolve().parent
SEEKER_IMGSZ = 1280
DEFAULT_INPUT = "images"
DEFAULT_OUTPUT = "output"
DEFAULT_NAME = "yolox-s"
COCO_CKPT_URL = (
    "https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_s.pth"
)
YOLOX_REPO = "https://github.com/Megvii-BaseDetection/YOLOX"
BANNED_NMS_OPS = (
    "NonMaxSuppression",
    "EfficientNMS_TRT",
    "BatchedNMS_TRT",
    "BatchedNMSDynamic_TRT",
    "EfficientNMS_ONNX",
)


def load_builder_module() -> Any:
    path = TOOLS / "build_tensorrt_engine.py"
    spec = importlib.util.spec_from_file_location("cuas_build_tensorrt_engine", path)
    if spec is None or spec.loader is None:
        raise ImportError(f"cannot load TensorRT builder from {path}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def refuse_ultralytics_import() -> None:
    if "ultralytics" in sys.modules:
        raise RuntimeError("REFUSED: ultralytics is already imported in this process")


def looks_like_ultralytics_archive(path: Path) -> str | None:
    """Detect Ultralytics .pt zip without unpickling (no code execution)."""
    if not path.is_file():
        return None
    try:
        if not zipfile.is_zipfile(path):
            return None
        names = zipfile.ZipFile(path).namelist()
    except (OSError, zipfile.BadZipFile):
        return None
    joined = " ".join(names).lower()
    if "ultralytics" in joined:
        return "ultralytics"
    return None


def refuse_checkpoint(path: Path, builder: Any) -> str | None:
    banned = builder.refuse_ultralytics_name(path)
    if banned:
        return banned
    name = path.name.lower()
    if name in {"yolov8n.pt", "yolov8s.pt", "yolov8m.pt", "yolov8l.pt", "yolov8x.pt"}:
        return name
    suffix = path.suffix.lower()
    if suffix == ".pt" and "yolo" in name and "yolox" not in name:
        return "ultralytics-style .pt"
    archive = looks_like_ultralytics_archive(path)
    if archive:
        return archive
    return None


def nms_ops_in_graph(onnx_path: Path) -> list[str]:
    import onnx  # type: ignore[import-untyped]

    model = onnx.load(str(onnx_path))
    found: list[str] = []
    for node in model.graph.node:
        if node.op_type in BANNED_NMS_OPS or any(tok in node.op_type for tok in ("NMS", "NonMax")):
            found.append(node.op_type)
    return found


def inspect_onnx(onnx_path: Path) -> dict[str, Any]:
    import onnx  # type: ignore[import-untyped]

    model = onnx.load(str(onnx_path))
    def _tensors(values: Any) -> list[dict[str, Any]]:
        out = []
        for t in values:
            dims = []
            for d in t.type.tensor_type.shape.dim:
                dims.append(d.dim_value if d.dim_value else (d.dim_param or 0))
            out.append({"name": t.name, "shape": dims})
        return out

    return {
        "ir_version": int(model.ir_version),
        "opset": [int(o.version) for o in model.opset_import],
        "inputs": _tensors(model.graph.input),
        "outputs": _tensors(model.graph.output),
        "nms_ops": nms_ops_in_graph(onnx_path),
        "producer": model.producer_name,
    }


def sidecar_payload(
    *,
    onnx_path: Path,
    imgsz: int,
    input_name: str,
    output_name: str,
    opset: int,
    num_classes: int,
    class_layout: str,
    decode_in_inference: bool,
    ckpt: Path | None,
    random_init: bool,
    engine_path: Path,
    onnx_sha: str | None,
    inspect: dict[str, Any] | None,
) -> dict[str, Any]:
    builder = load_builder_module()
    shape = f"1x3x{imgsz}x{imgsz}"
    argv = builder.engine_build_argv(
        onnx=onnx_path,
        engine=engine_path,
        input_name=input_name,
        shape=shape,
    )
    letterbox = "topleft"  # Megvii ValTransform / preproc, pad 114, 0–255
    return {
        "schema_version": 1,
        "kind": "cuas_yolox_onnx_export",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "detector": DEFAULT_NAME,
        "license": "Apache-2.0",
        "source": YOLOX_REPO,
        "ultralytics": False,
        "decode_in_inference": decode_in_inference,
        "nms": "cpu_cuas_vision",
        "imgsz": imgsz,
        "input_name": input_name,
        "output_name": output_name,
        "shape": shape,
        "opset": opset,
        "dynamic": False,
        "letterbox": letterbox,
        "input_scale": 1.0,
        "pad_value": 114,
        "class_layout": class_layout,
        "num_classes": num_classes,
        "random_init": random_init,
        "ckpt": str(ckpt.resolve()) if ckpt else None,
        "onnx": {"path": str(onnx_path.resolve()), "sha256": onnx_sha},
        "inspect": inspect,
        "runtime": {
            "letterbox_style": "topleft",
            "input_scale": 1.0,
            "note": (
                "Official Megvii YOLOX is top-left pad 114, RGB 0–255. "
                "cuas_vision defaults are center + /255 (drone-soft detector.cpp). "
                "Launch official COCO with letterbox_style:=topleft input_scale:=1.0"
            ),
        },
        "builder": {
            "script": str((TOOLS / "build_tensorrt_engine.py").resolve()),
            "argv": argv[1:],  # without interpreter; engine_build_argv includes it
            "command": argv,
        },
    }


def print_plan(args: argparse.Namespace) -> dict[str, Any]:
    out = args.out
    engine = args.engine or out.with_suffix(".fp16.engine")
    payload = sidecar_payload(
        onnx_path=out,
        imgsz=args.imgsz,
        input_name=args.input_name,
        output_name=args.output_name,
        opset=args.opset,
        num_classes=args.num_classes,
        class_layout=args.class_layout,
        decode_in_inference=not args.raw_head,
        ckpt=args.ckpt,
        random_init=args.random_init,
        engine_path=engine,
        onnx_sha=None,
        inspect=None,
    )
    print(json.dumps(payload, indent=2))
    return payload


def _ensure_yolox(yolox_root: Path | None) -> None:
    if yolox_root is not None:
        root = yolox_root.resolve()
        if not root.is_dir():
            raise FileNotFoundError(f"YOLOX root not a directory: {root}")
        sys.path.insert(0, str(root))
    try:
        import yolox  # type: ignore[import-untyped]  # noqa: F401
    except ImportError as exc:
        raise SystemExit(
            "REFUSED: Megvii YOLOX is not importable (Apache-2.0).\n"
            f"  git clone {YOLOX_REPO} && pip install -v -e YOLOX\n"
            "  then: python3 cuas/tools/export_yolox_onnx.py --yolox-root YOLOX --ckpt yolox_s.pth\n"
            "Do not pip install ultralytics. Do not pass yolov8n.pt."
        ) from exc


def _replace_silu(model: Any) -> Any:
    import torch.nn as nn  # type: ignore[import-untyped]
    from yolox.models.network_blocks import SiLU  # type: ignore[import-untyped]
    from yolox.utils import replace_module  # type: ignore[import-untyped]

    return replace_module(model, nn.SiLU, SiLU)


def export_onnx(args: argparse.Namespace) -> Path:
    refuse_ultralytics_import()
    _ensure_yolox(args.yolox_root)

    import torch  # type: ignore[import-untyped]
    from yolox.exp import get_exp  # type: ignore[import-untyped]

    if "ultralytics" in sys.modules:
        raise RuntimeError("REFUSED: ultralytics leaked into this process")

    exp = get_exp(str(args.exp_file) if args.exp_file else None, args.name)
    exp.num_classes = args.num_classes
    exp.test_size = (args.imgsz, args.imgsz)
    exp.input_size = (args.imgsz, args.imgsz)
    model = exp.get_model()
    model.eval()

    if not args.random_init:
        assert args.ckpt is not None
        try:
            ckpt = torch.load(str(args.ckpt), map_location="cpu", weights_only=False)
        except TypeError:
            ckpt = torch.load(str(args.ckpt), map_location="cpu")
        state = ckpt["model"] if isinstance(ckpt, dict) and "model" in ckpt else ckpt
        model.load_state_dict(state)

    model = _replace_silu(model)
    model.head.decode_in_inference = not args.raw_head

    args.out.parent.mkdir(parents=True, exist_ok=True)
    dummy = torch.zeros(1, 3, args.imgsz, args.imgsz)
    export_kwargs = {
        "input_names": [args.input_name],
        "output_names": [args.output_name],
        "opset_version": args.opset,
        "do_constant_folding": True,
    }
    # Torch 2.9+ defaults to the onnxscript/dynamo exporter. Megvii YOLOX is the
    # classic tracing path (same as YOLOX tools/export_onnx.py).
    try:
        torch.onnx.export(model, dummy, str(args.out), dynamo=False, **export_kwargs)
    except TypeError:
        torch.onnx.export(model, dummy, str(args.out), **export_kwargs)

    if args.simplify:
        import onnx  # type: ignore[import-untyped]
        from onnxsim import simplify  # type: ignore[import-untyped]

        loaded = onnx.load(str(args.out))
        simplified, ok = simplify(loaded)
        if not ok:
            raise RuntimeError("onnxsim failed to validate the simplified graph")
        onnx.save(simplified, str(args.out))

    return args.out


def download_coco_ckpt(dest: Path) -> Path:
    dest.parent.mkdir(parents=True, exist_ok=True)
    if dest.is_file() and dest.stat().st_size > 1024:
        return dest
    import urllib.request

    print(f"downloading Apache YOLOX-S COCO weights from {COCO_CKPT_URL}")
    urllib.request.urlretrieve(COCO_CKPT_URL, dest)
    return dest


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--ckpt", type=Path, default=None, help="Megvii YOLOX .pth (not yolov8n.pt)")
    p.add_argument("--out", type=Path, default=Path("yolox_s_1280.onnx"))
    p.add_argument("--engine", type=Path, default=None, help="hint path stamped into the sidecar")
    p.add_argument("--name", default=DEFAULT_NAME, help="Megvii exp name, default yolox-s")
    p.add_argument("--exp-file", type=Path, default=None, help="custom Exp (P2 / 3-class later)")
    p.add_argument("--yolox-root", type=Path, default=None, help="clone of Megvii YOLOX")
    p.add_argument("--imgsz", type=int, default=SEEKER_IMGSZ)
    p.add_argument("--input-name", default=DEFAULT_INPUT)
    p.add_argument("--output-name", default=DEFAULT_OUTPUT)
    p.add_argument("--opset", type=int, default=17)
    p.add_argument("--num-classes", type=int, default=80)
    p.add_argument("--class-layout", choices=("coco", "program"), default="coco")
    p.add_argument("--random-init", action="store_true", help="export graph without weights (SIL)")
    p.add_argument("--download-coco", action="store_true",
                   help="fetch official Apache YOLOX-S COCO .pth (not yolov8n.pt)")
    p.add_argument("--ckpt-dir", type=Path, default=Path.home() / ".cache" / "cuas" / "yolox")
    p.add_argument("--raw-head", action="store_true",
                   help="do not decode in-graph (refused unless --allow-raw-head)")
    p.add_argument("--allow-raw-head", action="store_true")
    p.add_argument("--simplify", action="store_true", help="run onnxsim if installed")
    p.add_argument("--print-plan", action="store_true",
                   help="print sidecar + builder argv; no torch / no weights")
    p.add_argument("--build-engine", action="store_true",
                   help="after export, run build_tensorrt_engine.py")
    p.add_argument("--allow-x86-sil", action="store_true",
                   help="pass through to the engine builder (SIL only)")
    p.add_argument("--force", action="store_true")
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    refuse_ultralytics_import()
    args = parse_args(argv)
    builder = load_builder_module()

    if args.name.lower() != DEFAULT_NAME and "yolox" not in args.name.lower():
        print(f"REFUSED: --name must be a Megvii YOLOX exp (got {args.name!r})")
        return 3
    if args.imgsz < 32 or args.imgsz % 32 != 0:
        print("REFUSED: --imgsz must be a multiple of 32 (seeker default 1280)")
        return 3
    if args.raw_head and not args.allow_raw_head:
        print("REFUSED: raw YOLOX head is not what cuas_vision decode_yolox expects; "
              "omit --raw-head (decode in-graph) or pass --allow-raw-head")
        return 3
    if args.class_layout == "program" and args.num_classes != 3:
        print("REFUSED: program class layout is 0=Uas,1=Bird,2=Person (--num-classes 3)")
        return 3

    if args.ckpt is not None:
        banned = refuse_checkpoint(args.ckpt, builder)
        if banned:
            print(f"REFUSED: checkpoint looks like Ultralytics ({banned}). "
                  "Export Megvii YOLOX-S Apache .pth. Do not copy yolov8n.pt.")
            return 3
        banned_out = builder.refuse_ultralytics_name(args.out)
        if banned_out:
            print(f"REFUSED: output name looks like Ultralytics ({banned_out})")
            return 3

    banned_out = builder.refuse_ultralytics_name(args.out)
    if banned_out:
        print(f"REFUSED: output name looks like Ultralytics ({banned_out})")
        return 3

    if args.print_plan:
        print_plan(args)
        return 0

    if args.download_coco:
        args.ckpt = download_coco_ckpt(args.ckpt_dir / "yolox_s.pth")
        banned = refuse_checkpoint(args.ckpt, builder)
        if banned:
            print(f"REFUSED: downloaded file looks like Ultralytics ({banned})")
            return 3

    if not args.random_init and (args.ckpt is None or not args.ckpt.is_file()):
        print("REFUSED: need --ckpt <yolox_s.pth>, --download-coco, --random-init, or --print-plan")
        return 3

    try:
        onnx_path = export_onnx(args)
    except SystemExit:
        raise
    except Exception as exc:  # noqa: BLE001 — surface export failures as REFUSED/FAILED
        print(f"FAILED: YOLOX ONNX export: {exc}")
        return 8

    if not onnx_path.is_file() or onnx_path.stat().st_size < 1024:
        print(f"FAILED: export wrote a missing or tiny file: {onnx_path}")
        return 8

    inspect: dict[str, Any] | None = None
    try:
        nms = nms_ops_in_graph(onnx_path)
        if nms:
            print(f"REFUSED: ONNX contains NMS ops {nms}; NMS stays in cuas_vision C++")
            return 3
        inspect = inspect_onnx(onnx_path)
    except ImportError:
        print("note: python-onnx not installed; skipped graph NMS check")

    engine = args.engine or onnx_path.with_suffix(".fp16.engine")
    payload = sidecar_payload(
        onnx_path=onnx_path,
        imgsz=args.imgsz,
        input_name=args.input_name,
        output_name=args.output_name,
        opset=args.opset,
        num_classes=args.num_classes,
        class_layout=args.class_layout,
        decode_in_inference=not args.raw_head,
        ckpt=args.ckpt,
        random_init=args.random_init,
        engine_path=engine,
        onnx_sha=builder.sha256(onnx_path),
        inspect=inspect,
    )
    meta_path = onnx_path.with_suffix(onnx_path.suffix + ".json")
    meta_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(payload, indent=2))
    print(f"wrote {onnx_path} and {meta_path}")

    if args.build_engine:
        argv = builder.engine_build_argv(
            onnx=onnx_path,
            engine=engine,
            input_name=args.input_name,
            shape=f"1x3x{args.imgsz}x{args.imgsz}",
            allow_x86_sil=args.allow_x86_sil,
            force=args.force,
            from_export=meta_path,
        )
        print("running:", " ".join(argv))
        raise SystemExit(_run(argv))
    return 0


def _run(argv: list[str]) -> int:
    import subprocess

    completed = subprocess.run(argv, check=False)
    return int(completed.returncode)


if __name__ == "__main__":
    raise SystemExit(main())
