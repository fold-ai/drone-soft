#!/usr/bin/env python3
"""CPU onnxruntime SIL backend for Megvii YOLOX-S when TensorRT is absent.

x86 Orin-TRT path is a stub. This is the SIL infer path: load the exported
Apache YOLOX-S ONNX, run onnxruntime, decode + NMS in-process (same contract
as ``cuas_vision`` C++).

Never imports Ultralytics. Never loads ``yolov8n.pt``. NMS is not in the graph.
"""
from __future__ import annotations

import argparse
import json
import sys
import zipfile
from pathlib import Path
from typing import Any

TOOLS = Path(__file__).resolve().parent
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

from yolox_decode import (  # noqa: E402
    LetterboxStyle,
    YoloxClassLayout,
    YoloxConfig,
    decode_yolox,
    make_letterbox,
    yolox_tensor_from_shape,
)

BANNED_NAME_TOKENS = (
    "yolov8",
    "yolo11",
    "yolo26",
    "yolo12",
    "ultralytics",
    "smoke_e2",
)
BANNED_NMS_OPS = (
    "NonMaxSuppression",
    "EfficientNMS_TRT",
    "BatchedNMS_TRT",
    "BatchedNMSDynamic_TRT",
    "EfficientNMS_ONNX",
)


def refuse_ultralytics_import() -> None:
    if "ultralytics" in sys.modules:
        raise RuntimeError("REFUSED: ultralytics is already imported in this process")


def refuse_ultralytics_name(path: Path) -> str | None:
    name = path.name.lower()
    for token in BANNED_NAME_TOKENS:
        if token in name:
            return token
    return None


def looks_like_ultralytics_archive(path: Path) -> str | None:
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


def refuse_model_path(path: Path) -> str | None:
    banned = refuse_ultralytics_name(path)
    if banned:
        return banned
    suffix = path.suffix.lower()
    if suffix == ".pt" and "yolo" in path.name.lower() and "yolox" not in path.name.lower():
        return "ultralytics-style .pt"
    if suffix == ".pth":
        return "pth-not-onnx"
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


def write_constant_yolox_onnx(
    path: Path,
    *,
    imgsz: int = 32,
    row: list[float] | None = None,
    input_name: str = "images",
    output_name: str = "output",
) -> Path:
    """Tiny ONNX that ignores pixels and emits one decoded YOLOX row (host tests)."""
    import numpy as np
    import onnx
    from onnx import TensorProto, helper, numpy_helper

    if row is None:
        # cx,cy,w,h,obj,cls0 on a 32x32 canvas (identity letterbox).
        row = [16.0, 16.0, 8.0, 8.0, 0.9, 0.95]
    decoded = np.asarray([[row]], dtype=np.float32)  # [1, 1, C]
    images = helper.make_tensor_value_info(
        input_name, TensorProto.FLOAT, [1, 3, imgsz, imgsz]
    )
    output = helper.make_tensor_value_info(
        output_name, TensorProto.FLOAT, list(decoded.shape)
    )
    const = numpy_helper.from_array(decoded, name="decoded")
    zero = numpy_helper.from_array(
        np.zeros((1, 3, imgsz, imgsz), dtype=np.float32), name="zero"
    )
    graph = helper.make_graph(
        [
            helper.make_node("Mul", [input_name, "zero"], ["unused"]),
            helper.make_node("Identity", ["decoded"], [output_name]),
        ],
        "cuas_yolox_sil_const",
        [images],
        [output],
        [const, zero],
    )
    model = helper.make_model(
        graph,
        opset_imports=[helper.make_opsetid("", 17)],
        producer_name="cuas_yolox_sil",
    )
    model.ir_version = 10
    onnx.checker.check_model(model)
    path.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(model, str(path))
    return path


def letterbox_nchw(
    bgr: Any,
    cfg: YoloxConfig,
) -> tuple[Any, Any]:
    """BGR HWC uint8 → NCHW RGB float32, Megvii pad-114 letterbox."""
    import numpy as np

    if bgr.ndim != 3 or bgr.shape[2] != 3:
        raise ValueError("expected HWC BGR image")
    src_h, src_w = int(bgr.shape[0]), int(bgr.shape[1])
    lb = make_letterbox(src_w, src_h, cfg.imgsz, cfg.letterbox_style)
    canvas = np.full((cfg.imgsz, cfg.imgsz, 3), cfg.pad_value, dtype=np.uint8)
    try:
        import cv2  # type: ignore[import-untyped]

        resized = cv2.resize(bgr, (lb.resized_w, lb.resized_h), interpolation=cv2.INTER_LINEAR)
    except ImportError:
        # Nearest-neighbor fallback for host tests without OpenCV.
        ys = (np.linspace(0, src_h, lb.resized_h, endpoint=False)).astype(np.int32)
        xs = (np.linspace(0, src_w, lb.resized_w, endpoint=False)).astype(np.int32)
        resized = bgr[ys][:, xs]
    x = min(max(int(lb.pad_x), 0), max(0, cfg.imgsz - 1))
    y = min(max(int(lb.pad_y), 0), max(0, cfg.imgsz - 1))
    w = min(lb.resized_w, cfg.imgsz - x)
    h = min(lb.resized_h, cfg.imgsz - y)
    if w > 0 and h > 0:
        canvas[y : y + h, x : x + w] = resized[:h, :w]
    rgb = canvas[:, :, ::-1].astype(np.float32) * float(cfg.input_scale)
    nchw = np.transpose(rgb, (2, 0, 1))[None, ...]
    return nchw, lb


class OrtYoloxSession:
    """onnxruntime CPU session. TensorRT stays Orin-only."""

    def __init__(self, onnx_path: Path, cfg: YoloxConfig | None = None) -> None:
        refuse_ultralytics_import()
        banned = refuse_model_path(onnx_path)
        if banned:
            raise RuntimeError(
                f"REFUSED: model looks like Ultralytics ({banned}). "
                "Use Megvii YOLOX-S Apache ONNX. Do not copy yolov8n.pt."
            )
        if not onnx_path.is_file():
            raise FileNotFoundError(f"ONNX not found: {onnx_path}")
        try:
            nms = nms_ops_in_graph(onnx_path)
            if nms:
                raise RuntimeError(
                    f"REFUSED: ONNX contains NMS ops {nms}; NMS stays in cuas_vision / this SIL"
                )
        except ImportError:
            pass
        import onnxruntime as ort  # type: ignore[import-untyped]

        so = ort.SessionOptions()
        so.intra_op_num_threads = 1
        so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_BASIC
        self.sess = ort.InferenceSession(
            str(onnx_path), sess_options=so, providers=["CPUExecutionProvider"]
        )
        self.input_name = self.sess.get_inputs()[0].name
        self.output_name = self.sess.get_outputs()[0].name
        in_shape = list(self.sess.get_inputs()[0].shape)
        self.cfg = cfg or YoloxConfig()
        if len(in_shape) >= 4 and isinstance(in_shape[-1], int) and in_shape[-1] > 0:
            self.cfg.imgsz = int(in_shape[-1])
        self.onnx_path = onnx_path

    def infer_nchw(self, nchw: Any) -> tuple[Any, list[int]]:
        import numpy as np

        feeds = {self.input_name: np.ascontiguousarray(nchw, dtype=np.float32)}
        out = self.sess.run([self.output_name], feeds)[0]
        arr = np.ascontiguousarray(out, dtype=np.float32)
        return arr, [int(d) for d in arr.shape]

    def detect_bgr(self, bgr: Any) -> list[Any]:
        nchw, lb = letterbox_nchw(bgr, self.cfg)
        arr, dims = self.infer_nchw(nchw)
        tensor = yolox_tensor_from_shape(arr.reshape(-1), dims)
        return decode_yolox(tensor, lb, self.cfg)

    def detect_dummy(self) -> tuple[list[Any], list[int]]:
        import numpy as np

        nchw = np.zeros((1, 3, self.cfg.imgsz, self.cfg.imgsz), dtype=np.float32)
        arr, dims = self.infer_nchw(nchw)
        lb = make_letterbox(self.cfg.imgsz, self.cfg.imgsz, self.cfg.imgsz, self.cfg.letterbox_style)
        tensor = yolox_tensor_from_shape(arr.reshape(-1), dims)
        return decode_yolox(tensor, lb, self.cfg), dims


def boxes_as_dicts(boxes: list[Any]) -> list[dict[str, Any]]:
    return [
        {
            "u": b.u,
            "v": b.v,
            "w": b.w,
            "h": b.h,
            "score": b.score,
            "class_id": b.class_id,
            "p_uas": b.p_uas,
            "p_bird": b.p_bird,
            "p_person": b.p_person,
        }
        for b in boxes
    ]


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--onnx", type=Path, default=None, help="Megvii YOLOX-S ONNX (not yolov8n.pt)")
    p.add_argument("--image", type=Path, default=None, help="optional BGR image")
    p.add_argument("--dummy", action="store_true", help="run a zeros NCHW tensor (shape smoke)")
    p.add_argument("--write-fixture", type=Path, default=None, help="write tiny constant-output ONNX")
    p.add_argument("--imgsz", type=int, default=None)
    p.add_argument("--conf", type=float, default=0.25)
    p.add_argument("--class-layout", choices=("coco", "program"), default="coco")
    p.add_argument("--letterbox-style", choices=("topleft", "center"), default="topleft")
    p.add_argument("--input-scale", type=float, default=1.0, help="Megvii native is 1.0 (RGB 0-255)")
    p.add_argument("--inspect", action="store_true")
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    refuse_ultralytics_import()
    args = parse_args(argv)

    if args.write_fixture is not None:
        banned = refuse_ultralytics_name(args.write_fixture)
        if banned:
            print(f"REFUSED: fixture name looks like Ultralytics ({banned})")
            return 3
        write_constant_yolox_onnx(args.write_fixture, imgsz=args.imgsz or 32)
        print(f"wrote fixture {args.write_fixture}")
        return 0

    if args.onnx is None:
        print("REFUSED: need --onnx <yolox_s_1280.onnx> or --write-fixture")
        return 3

    banned = refuse_model_path(args.onnx)
    if banned:
        print(
            f"REFUSED: model looks like Ultralytics ({banned}). "
            "Use Megvii YOLOX-S Apache ONNX. Do not copy yolov8n.pt."
        )
        return 3

    if args.inspect:
        try:
            print(json.dumps(inspect_onnx(args.onnx), indent=2))
        except ImportError as exc:
            print(f"FAILED: python-onnx required for --inspect: {exc}")
            return 8
        return 0

    cfg = YoloxConfig(
        imgsz=args.imgsz or 1280,
        conf_thresh=args.conf,
        class_layout=YoloxClassLayout.Coco
        if args.class_layout == "coco"
        else YoloxClassLayout.Program,
        letterbox_style=LetterboxStyle.TopLeft
        if args.letterbox_style == "topleft"
        else LetterboxStyle.Center,
        input_scale=args.input_scale,
    )
    try:
        sess = OrtYoloxSession(args.onnx, cfg)
    except RuntimeError as exc:
        print(str(exc))
        return 3
    except FileNotFoundError as exc:
        print(f"FAILED: {exc}")
        return 8

    if args.image is not None:
        import numpy as np

        try:
            import cv2  # type: ignore[import-untyped]

            bgr = cv2.imread(str(args.image), cv2.IMREAD_COLOR)
        except ImportError:
            bgr = None
        if bgr is None:
            print(f"FAILED: cannot read image {args.image}")
            return 8
        boxes = sess.detect_bgr(bgr)
        payload = {
            "backend": "yolox_ort",
            "onnx": str(args.onnx.resolve()),
            "imgsz": sess.cfg.imgsz,
            "detections": boxes_as_dicts(boxes),
        }
        print(json.dumps(payload, indent=2))
        return 0

    boxes, dims = sess.detect_dummy()
    payload = {
        "backend": "yolox_ort",
        "onnx": str(args.onnx.resolve()),
        "imgsz": sess.cfg.imgsz,
        "output_shape": dims,
        "detections": boxes_as_dicts(boxes),
        "ultralytics": False,
        "note": "zeros input; use --image for a real frame",
    }
    print(json.dumps(payload, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
