#!/usr/bin/env python3
"""Lab-only HDMI balloon / dark-blob HUD.

Copied from drone-soft `tools/first_test_hdmi_preview.py` **without**:
  --yolo, ultralytics, yolov8n.pt, companion Unix IPC.

This is a bench monitor path (balloon vs dark sky blob). It is not the seeker
lock, not YOLOX, and not a fire cue. Do not ship on the interceptor.

  python3 cuas/tools/lab/hdmi_blob_hud.py --webcam 0 --target balloon
"""
from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from typing import List, Optional, Sequence

try:
    import cv2
    import numpy as np
except ImportError as exc:  # pragma: no cover
    raise SystemExit("install python3-opencv / numpy") from exc


@dataclass
class Box:
    x: float
    y: float
    w: float
    h: float
    conf: float
    class_id: int  # 0 balloon, 1 dark/wing — lab labels only


@dataclass
class Grab:
    gray: "np.ndarray"
    bgr: "np.ndarray"


class WebcamSource:
    def __init__(self, index: int, width: int, height: int) -> None:
        self.cap = cv2.VideoCapture(index)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        if not self.cap.isOpened():
            raise SystemExit(f"cannot open webcam {index}")

    def read(self) -> Optional[Grab]:
        ok, frame = self.cap.read()
        if not ok or frame is None:
            return None
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        return Grab(gray=gray, bgr=frame)

    def close(self) -> None:
        self.cap.release()


class AravisSource:
    def __init__(self) -> None:
        try:
            gi = __import__("gi")
            gi.require_version("Aravis", "0.8")
            from gi.repository import Aravis
        except Exception as exc:  # pragma: no cover
            raise SystemExit(
                "JAI USB3 Vision needs Aravis: sudo apt-get install python3-gi gir1.2-aravis-0.8"
            ) from exc
        Aravis.update_device_list()
        if Aravis.get_n_devices() == 0:
            raise SystemExit("no USB3 Vision camera found")
        self.cam = Aravis.Camera.new(None)
        try:
            self.cam.set_pixel_format_from_string("Mono8")
        except Exception:
            pass
        self.stream = self.cam.create_stream(None, None)
        payload = self.cam.get_payload()
        for _ in range(8):
            self.stream.push_buffer(Aravis.Buffer.new_allocate(payload))
        self.cam.start_acquisition()

    def read(self) -> Optional[Grab]:
        buf = self.stream.timeout_pop_buffer(200000)
        if buf is None:
            return None
        try:
            data = buf.get_data()
            w = buf.get_image_width()
            h = buf.get_image_height()
            gray = np.frombuffer(data, dtype=np.uint8, count=w * h).reshape((h, w))
            return Grab(gray=gray, bgr=cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR))
        finally:
            self.stream.push_buffer(buf)

    def close(self) -> None:
        try:
            self.cam.stop_acquisition()
        except Exception:
            pass


def range_from_width(box_w_px: float, frame_w: int, known_w: float, hfov_deg: float) -> float:
    if box_w_px <= 1 or frame_w <= 1 or known_w <= 0:
        return float("nan")
    focal = (frame_w / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return (known_w * focal) / box_w_px


def _boxes_from_mask(mask: "np.ndarray", class_id: int, min_side: int, roundish: bool) -> List[Box]:
    h, w = mask.shape[:2]
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    boxes: List[Box] = []
    for contour in contours:
        x, y, bw, bh = cv2.boundingRect(contour)
        if bw < min_side or bh < min_side:
            continue
        if y + bh > int(h * 0.88):
            continue
        area = float(bw * bh)
        if area < 80 or area > 0.35 * w * h:
            continue
        ext = cv2.contourArea(contour) / area
        if ext < 0.25:
            continue
        if roundish:
            ratio = bw / float(bh)
            if ratio < 0.45 or ratio > 2.2:
                continue
        boxes.append(Box(float(x), float(y), float(bw), float(bh), min(0.99, 0.35 + 0.5 * ext), class_id))
    return boxes


def find_airborne_blobs(gray: "np.ndarray", target: str) -> List[Box]:
    h, w = gray.shape[:2]
    blur = cv2.GaussianBlur(gray, (7, 7), 0)
    boxes: List[Box] = []
    want_balloon = target in ("balloon", "sky")
    want_drone = target in ("drone", "sky")
    if want_balloon:
        if float(np.mean(gray)) > 140:
            bright = cv2.threshold(blur, max(180, int(np.percentile(gray, 92))), 255, cv2.THRESH_BINARY)[1]
        else:
            bright = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[1]
        bright = cv2.morphologyEx(bright, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        boxes.extend(_boxes_from_mask(bright, 0, 14, True))
        for box in _boxes_from_mask(bright, 1, 8, False):
            if 2.2 < (box.w / max(1.0, box.h)) <= 8.0:
                boxes.append(box)
    if want_drone:
        sky = float(np.median(gray[: max(8, h // 3), :]))
        thresh = max(20, min(120, int(sky * 0.55)))
        dark = cv2.threshold(blur, thresh, 255, cv2.THRESH_BINARY_INV)[1]
        dark[int(h * 0.72) :, :] = 0
        dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        boxes.extend(_boxes_from_mask(dark, 1, 8, False))
    boxes.sort(key=lambda b: b.conf, reverse=True)
    return boxes[:8]


def pick_lock(boxes: Sequence[Box], frame_w: int, frame_h: int) -> Optional[Box]:
    cx, cy = frame_w / 2.0, frame_h / 2.0
    best = None
    best_d = 1e18
    for box in boxes:
        if box.conf < 0.28:
            continue
        u = box.x + 0.5 * box.w
        v = box.y + 0.5 * box.h
        if v > 0.88 * frame_h:
            continue
        d = (u - cx) ** 2 + (v - cy) ** 2
        if d < best_d:
            best_d = d
            best = box
    return best


def draw_hud(bgr: "np.ndarray", boxes: List[Box], lock: Optional[Box], hits: int, fps: float,
             target: str, source: str) -> "np.ndarray":
    vis = bgr
    h, w = vis.shape[:2]
    cv2.drawMarker(vis, (w // 2, h // 2), (80, 80, 80), cv2.MARKER_CROSS, 24, 1)
    for box in boxes:
        cv2.rectangle(vis, (int(box.x), int(box.y)), (int(box.x + box.w), int(box.y + box.h)), (0, 180, 0), 1)
    locked = hits >= 2 and lock is not None
    if lock is not None:
        color = (0, 0, 255) if locked else (0, 165, 255)
        kind = "BALLOON" if lock.class_id == 0 else "WING"
        cv2.putText(vis, ("LOCK " if locked else "HOLD ") + kind,
                    (int(lock.x), max(24, int(lock.y) - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, color, 2)
    cv2.putText(vis, f"LAB HDMI blob  src={source}  target={target}  fps={fps:.1f}  (not YOLOX)",
                (16, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    return vis


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--webcam", type=int, default=-1)
    parser.add_argument("--target", choices=("sky", "balloon", "drone"), default="sky")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--hfov", type=float, default=10.0)
    parser.add_argument("--display", default="CUAS lab HDMI blob")
    args = parser.parse_args()
    if args.webcam >= 0:
        source: WebcamSource | AravisSource = WebcamSource(args.webcam, args.width, args.height)
        source_name = f"webcam{args.webcam}"
    else:
        source = AravisSource()
        source_name = "aravis-jai"
    cv2.namedWindow(args.display, cv2.WINDOW_NORMAL)
    hits = 0
    last: Optional[Box] = None
    window_t = time.time()
    window_n = 0
    fps = 0.0
    try:
        while True:
            grab = source.read()
            if grab is None:
                continue
            h, w = grab.gray.shape[:2]
            boxes = find_airborne_blobs(grab.gray, args.target)
            lock = pick_lock(boxes, w, h)
            if lock is not None:
                hits = min(hits + 1, 30)
                last = lock
            else:
                hits = max(0, hits - 1)
                if hits == 0:
                    last = None
            vis = draw_hud(grab.bgr, boxes, last, hits, fps, args.target, source_name)
            cv2.imshow(args.display, vis)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            window_n += 1
            now = time.time()
            if now - window_t >= 1.0:
                fps = window_n / (now - window_t)
                window_t = now
                window_n = 0
    finally:
        source.close()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
