#!/usr/bin/env python3
"""Python port of cuas_vision YOLOX letterbox + decode + class-aware NMS.

Matches ``cuas/src/cuas_vision/src/yolox_decode.cpp`` closely enough for SIL
and host tests. NMS stays here (or in C++), never inside ONNX / TensorRT.
Not Ultralytics. Not yolov8.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
from typing import Iterable, Sequence

CLASS_UNKNOWN = 0
CLASS_UAS = 1
CLASS_BIRD = 2
CLASS_PERSON = 4


class YoloxClassLayout(IntEnum):
    Program = 0  # 0=Uas, 1=Bird, 2=Person
    Coco = 1  # 0=Person, 14=Bird, else Uas


class LetterboxStyle(IntEnum):
    Center = 0
    TopLeft = 1


@dataclass
class YoloxConfig:
    imgsz: int = 1280
    conf_thresh: float = 0.25
    nms_iou: float = 0.45
    class_layout: YoloxClassLayout = YoloxClassLayout.Program
    input_scale: float = 1.0 / 255.0
    pad_value: int = 114
    max_dets: int = 32
    letterbox_style: LetterboxStyle = LetterboxStyle.Center


@dataclass
class Letterbox:
    imgsz: int = 1280
    src_w: int = 0
    src_h: int = 0
    scale: float = 1.0
    pad_x: float = 0.0
    pad_y: float = 0.0
    resized_w: int = 0
    resized_h: int = 0
    style: LetterboxStyle = LetterboxStyle.Center


@dataclass
class YoloxBox:
    u: float = 0.0
    v: float = 0.0
    w: float = 0.0
    h: float = 0.0
    score: float = 0.0
    class_id: int = CLASS_UAS
    p_uas: float = 0.0
    p_bird: float = 0.0
    p_person: float = 0.0


@dataclass
class YoloxTensor:
    data: Sequence[float]
    n: int = 0
    c: int = 0
    channel_first: bool = False


def make_letterbox(
    src_w: int, src_h: int, imgsz: int, style: LetterboxStyle = LetterboxStyle.Center
) -> Letterbox:
    lb = Letterbox(imgsz=imgsz, src_w=src_w, src_h=src_h, style=style)
    if src_w <= 0 or src_h <= 0 or imgsz <= 0:
        return lb
    lb.scale = min(imgsz / float(src_w), imgsz / float(src_h))
    lb.resized_w = max(1, int(round(src_w * lb.scale)))
    lb.resized_h = max(1, int(round(src_h * lb.scale)))
    if style == LetterboxStyle.Center:
        lb.pad_x = 0.5 * float(imgsz - lb.resized_w)
        lb.pad_y = 0.5 * float(imgsz - lb.resized_h)
    else:
        lb.pad_x = 0.0
        lb.pad_y = 0.0
    return lb


def box_iou_xywh(
    ax: float, ay: float, aw: float, ah: float, bx: float, by: float, bw: float, bh: float
) -> float:
    x1 = max(ax, bx)
    y1 = max(ay, by)
    x2 = min(ax + aw, bx + bw)
    y2 = min(ay + ah, by + bh)
    intersection = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    total = aw * ah + bw * bh - intersection
    return intersection / total if total > 0.0 else 0.0


def unletterbox_cxcywh(lb: Letterbox, cx: float, cy: float, w: float, h: float, out: YoloxBox) -> None:
    if lb.scale <= 0.0:
        return
    x = (cx - 0.5 * w - lb.pad_x) / lb.scale
    y = (cy - 0.5 * h - lb.pad_y) / lb.scale
    bw = w / lb.scale
    bh = h / lb.scale
    src_w = float(max(1, lb.src_w))
    src_h = float(max(1, lb.src_h))
    x = min(max(x, 0.0), src_w)
    y = min(max(y, 0.0), src_h)
    bw = min(max(bw, 0.0), src_w - x)
    bh = min(max(bh, 0.0), src_h - y)
    out.u = x + 0.5 * bw
    out.v = y + 0.5 * bh
    out.w = bw
    out.h = bh


def map_yolox_class(class_index: int, layout: YoloxClassLayout) -> int:
    if class_index < 0:
        return CLASS_UNKNOWN
    if layout == YoloxClassLayout.Program:
        if class_index == 0:
            return CLASS_UAS
        if class_index == 1:
            return CLASS_BIRD
        if class_index == 2:
            return CLASS_PERSON
        return CLASS_UAS
    if class_index == 0:
        return CLASS_PERSON
    if class_index == 14:
        return CLASS_BIRD
    return CLASS_UAS


def box_iou_cxcywh(a: YoloxBox, b: YoloxBox) -> float:
    return box_iou_xywh(
        a.u - 0.5 * a.w, a.v - 0.5 * a.h, a.w, a.h, b.u - 0.5 * b.w, b.v - 0.5 * b.h, b.w, b.h
    )


def nms_class_aware(dets: Iterable[YoloxBox], iou_thresh: float, max_dets: int) -> list[YoloxBox]:
    ordered = sorted(dets, key=lambda d: d.score, reverse=True)
    kept: list[YoloxBox] = []
    for cand in ordered:
        suppressed = False
        for prior in kept:
            if cand.class_id == prior.class_id and box_iou_cxcywh(cand, prior) > iou_thresh:
                suppressed = True
                break
        if not suppressed:
            kept.append(cand)
        if len(kept) >= max(1, max_dets):
            break
    return kept


def _at(t: YoloxTensor, pred: int, attr: int) -> float:
    if t.channel_first:
        return float(t.data[attr * t.n + pred])
    return float(t.data[pred * t.c + attr])


def yolox_tensor_from_shape(data: Sequence[float], dims: Sequence[int]) -> YoloxTensor:
    t = YoloxTensor(data=data)
    if data is None or not dims:
        return t

    def looks_like_attrs(d: int) -> bool:
        return 4 <= d <= 128

    start = 0
    ndims = len(dims)
    while start < ndims - 1 and dims[start] == 1:
        start += 1
    rank = ndims - start
    if rank == 1:
        if looks_like_attrs(dims[start]):
            t.n, t.c = 1, dims[start]
        else:
            t.n, t.c = dims[start], 1
        return t
    a, b = dims[start], dims[start + 1]
    a_c, b_c = looks_like_attrs(a), looks_like_attrs(b)
    if a_c and not b_c:
        t.channel_first, t.c, t.n = True, a, b
    elif b_c and not a_c:
        t.channel_first, t.n, t.c = False, a, b
    elif a <= b:
        t.channel_first, t.c, t.n = True, a, b
    else:
        t.channel_first, t.n, t.c = False, a, b
    return t


def decode_yolox(t: YoloxTensor, lb: Letterbox, cfg: YoloxConfig) -> list[YoloxBox]:
    if t.data is None or t.n <= 0 or t.c < 4:
        return []
    cls0 = 5 if t.c > 5 else 4
    cand: list[YoloxBox] = []
    for i in range(t.n):
        cx, cy, w, h = _at(t, i, 0), _at(t, i, 1), _at(t, i, 2), _at(t, i, 3)
        obj = _at(t, i, 4) if t.c > 5 else 1.0
        best = 0.0
        best_k = 0
        if t.c > cls0:
            for k in range(cls0, t.c):
                s = _at(t, i, k)
                if s > best:
                    best = s
                    best_k = k - cls0
        else:
            best = obj
        score = obj * best
        if score < cfg.conf_thresh:
            continue
        box = YoloxBox()
        unletterbox_cxcywh(lb, cx, cy, w, h, box)
        if box.w < 1.0 or box.h < 1.0:
            continue
        box.score = score
        box.class_id = map_yolox_class(best_k, cfg.class_layout)
        if cfg.class_layout == YoloxClassLayout.Program:

            def cls(idx: int, i: int = i) -> float:
                k = cls0 + idx
                return obj * _at(t, i, k) if k < t.c else 0.0

            box.p_uas, box.p_bird, box.p_person = cls(0), cls(1), cls(2)
        else:
            for k in range(cls0, t.c):
                s = obj * _at(t, i, k)
                idx = k - cls0
                if idx == 0:
                    box.p_person += s
                elif idx == 14:
                    box.p_bird += s
                else:
                    box.p_uas = max(box.p_uas, s)
        cand.append(box)
    return nms_class_aware(cand, cfg.nms_iou, cfg.max_dets)
