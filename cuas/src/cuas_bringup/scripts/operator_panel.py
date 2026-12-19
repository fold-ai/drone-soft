#!/usr/bin/env python3
"""Minimal C-UAS operator panel: HTML + ICD alias /cuas/seeker/image.

Serves designate / arm / abort, lock quality, bird vs drone, seeker JPEG/BMP.
Use --static-only to demo the HTML without ROS.
"""

from __future__ import annotations

import argparse
import json
import struct
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Optional
from urllib.parse import urlparse

CLASS_NAME = {0: "UNKNOWN", 1: "DRONE", 2: "BIRD", 3: "FRIENDLY", 4: "PERSON"}

SHARE_CANDIDATES = [
    Path(__file__).resolve().parent.parent / "operator",
    Path("/opt/ros/jazzy/share/cuas_bringup/operator"),
]


def operator_dir() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory

        p = Path(get_package_share_directory("cuas_bringup")) / "operator"
        if p.is_dir():
            return p
    except Exception:
        pass
    for c in SHARE_CANDIDATES:
        if c.is_dir():
            return c
    return SHARE_CANDIDATES[0]


def identity_cov() -> list[float]:
    a = [0.0] * 36
    for i in range(6):
        a[i * 6 + i] = 1.0
    return a


def rgb_bmp(width: int, height: int, rgb: bytes) -> bytes:
    row = (width * 3 + 3) & ~3
    pad = row - width * 3
    body = bytearray()
    for y in range(height - 1, -1, -1):
        off = y * width * 3
        # BMP is BGR
        chunk = bytearray()
        for x in range(width):
            r, g, b = rgb[off + x * 3 : off + x * 3 + 3]
            chunk.extend((b, g, r))
        body.extend(chunk)
        body.extend(b"\x00" * pad)
    offset = 54
    size = offset + len(body)
    header = struct.pack(
        "<2sIHHII",
        b"BM",
        size,
        0,
        0,
        offset,
        40,
    ) + struct.pack(
        "<iiHHIIiiII",
        width,
        height,
        1,
        24,
        0,
        len(body),
        2835,
        2835,
        0,
        0,
    )
    return header + bytes(body)


def placeholder_bmp(label: str, color: tuple[int, int, int], w: int = 320, h: int = 240) -> bytes:
    r, g, b = color
    buf = bytearray(w * h * 3)
    for y in range(h):
        for x in range(w):
            i = (y * w + x) * 3
            in_box = 80 < x < 240 and 70 < y < 170
            if in_box:
                buf[i : i + 3] = bytes((r, g, b))
            else:
                buf[i : i + 3] = b"\x12\x16\x1c"
    _ = label
    return rgb_bmp(w, h, bytes(buf))


def image_to_bmp(msg: Any) -> Optional[bytes]:
    encoding = getattr(msg, "encoding", "")
    width = int(msg.width)
    height = int(msg.height)
    step = int(msg.step)
    data = bytes(msg.data)
    if encoding not in ("rgb8", "bgr8") or width <= 0 or height <= 0:
        return None
    rgb = bytearray(width * height * 3)
    for y in range(height):
        row = data[y * step : y * step + width * 3]
        if encoding == "bgr8":
            for x in range(width):
                b, g, r = row[x * 3 : x * 3 + 3]
                i = (y * width + x) * 3
                rgb[i : i + 3] = bytes((r, g, b))
        else:
            rgb[y * width * 3 : (y + 1) * width * 3] = row
    return rgb_bmp(width, height, bytes(rgb))


class PanelState:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.mock = False
        self.bmp = placeholder_bmp("NO IMAGE", (80, 80, 90))
        self.status: dict[str, Any] = {
            "classification": 0,
            "quality": 0.0,
            "locked": False,
            "nis": 0.0,
            "mode": 0,
            "track_id": 0,
            "reason": "",
            "inhibit_people": False,
            "inhibit_ground": False,
            "site_clear": False,
            "effector_arm": False,
            "seeker_image_topic": "/cuas/seeker/image",
            "mock": False,
        }

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            return dict(self.status)

    def set_bmp(self, bmp: bytes) -> None:
        with self.lock:
            self.bmp = bmp

    def get_bmp(self) -> bytes:
        with self.lock:
            return self.bmp

    def update(self, **kwargs: Any) -> None:
        with self.lock:
            self.status.update(kwargs)


STATE = PanelState()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt: str, *args: Any) -> None:
        return

    def _send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self) -> None:  # noqa: N802
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()

    def do_GET(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        root = operator_dir()
        if path in ("/", "/index.html", "/operator_panel.html"):
            self._send(200, (root / "operator_panel.html").read_bytes(), "text/html; charset=utf-8")
            return
        if path.endswith("foxglove_layout.json"):
            self._send(200, (root / "foxglove_layout.json").read_bytes(), "application/json")
            return
        if path == "/api/status":
            body = json.dumps(STATE.snapshot()).encode()
            self._send(200, body, "application/json")
            return
        if path.startswith("/api/seeker"):
            self._send(200, STATE.get_bmp(), "image/bmp")
            return
        self._send(404, b"not found", "text/plain")

    def do_POST(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        n = int(self.headers.get("Content-Length", "0") or 0)
        raw = self.rfile.read(n) if n else b"{}"
        try:
            payload = json.loads(raw.decode() or "{}")
        except json.JSONDecodeError:
            payload = {}
        result = ROS.dispatch(path, payload)
        self._send(200, json.dumps(result).encode(), "application/json")


class RosBridge:
    def __init__(self) -> None:
        self.node = None
        self.cli_des = None
        self.cli_arm = None
        self.pub_op = None
        self.DesignateTarget = None
        self.RequestArmTakeoff = None
        self.OperatorCommand = None
        self.KinematicState = None

    def attach(self, node: Any) -> None:
        import rclpy
        from cuas_msgs.msg import KinematicState, MissionMode, OperatorCommand, SafetyInhibits, SeekerMeasurement
        from cuas_msgs.srv import DesignateTarget, RequestArmTakeoff
        from sensor_msgs.msg import Image

        self.node = node
        self.DesignateTarget = DesignateTarget
        self.RequestArmTakeoff = RequestArmTakeoff
        self.OperatorCommand = OperatorCommand
        self.KinematicState = KinematicState
        qos_be = rclpy.qos.QoSProfile(depth=5, reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT)
        qos_rel = 10
        node.create_subscription(SeekerMeasurement, "/cuas/seeker/measurement", self._on_seeker, qos_be)
        node.create_subscription(MissionMode, "/cuas/onboard/mission_mode", self._on_mode, qos_rel)
        node.create_subscription(SafetyInhibits, "/cuas/ground/safety_inhibits", self._on_inh, qos_rel)
        node.create_subscription(Image, "/camera/image_raw", self._on_raw, qos_be)
        self.pub_image = node.create_publisher(Image, "/cuas/seeker/image", qos_be)
        self.pub_op = node.create_publisher(OperatorCommand, "/cuas/ground/operator_command", qos_rel)
        self.cli_des = node.create_client(DesignateTarget, "/cuas/ground/designate")
        self.cli_arm = node.create_client(RequestArmTakeoff, "/cuas/onboard/request_arm_takeoff")

    def _on_seeker(self, msg: Any) -> None:
        STATE.update(
            classification=int(msg.classification),
            quality=float(msg.quality),
            locked=bool(msg.locked),
            nis=float(msg.nis),
            track_id=int(msg.associated_track_id or 0),
            mock=False,
        )

    def _on_mode(self, msg: Any) -> None:
        STATE.update(mode=int(msg.mode), reason=str(msg.reason), effector_arm=bool(msg.effector_arm))

    def _on_inh(self, msg: Any) -> None:
        STATE.update(
            inhibit_people=bool(msg.inhibit_people),
            inhibit_ground=bool(msg.inhibit_ground),
            site_clear=bool(msg.site_clear),
        )

    def _on_raw(self, msg: Any) -> None:
        self.pub_image.publish(msg)
        bmp = image_to_bmp(msg)
        if bmp:
            STATE.set_bmp(bmp)

    def dispatch(self, path: str, payload: dict[str, Any]) -> dict[str, Any]:
        if STATE.mock or self.node is None:
            return self._mock_dispatch(path, payload)
        track_id = int(payload.get("track_id") or 42)
        if path == "/api/designate":
            return self._designate(payload, track_id)
        if path == "/api/arm":
            return self._arm(track_id)
        if path == "/api/abort":
            return self._abort(track_id)
        return {"ok": False, "reason": "unknown command"}

    def _wait_future(self, fut: Any, timeout_sec: float) -> Any:
        import time

        deadline = time.time() + timeout_sec
        while not fut.done() and time.time() < deadline:
            time.sleep(0.02)
        if not fut.done() or fut.result() is None:
            return None
        return fut.result()

    def _designate(self, payload: dict[str, Any], track_id: int) -> dict[str, Any]:
        req = self.DesignateTarget.Request()
        req.track_id = track_id
        req.frame = 0
        req.classification = int(payload.get("classification", 1))
        req.engage_authorized = bool(payload.get("engage_authorized", True))
        req.covariance = identity_cov()
        st = self.KinematicState()
        pos = payload.get("position") or [80.0, 2.0, -20.0]
        vel = payload.get("velocity") or [-12.0, 0.0, 0.0]
        st.position = [float(pos[0]), float(pos[1]), float(pos[2])]
        st.velocity = [float(vel[0]), float(vel[1]), float(vel[2])]
        req.last_state = st
        if not self.cli_des.wait_for_service(timeout_sec=2.0):
            return {"ok": False, "reason": "designate service unavailable"}
        res = self._wait_future(self.cli_des.call_async(req), 3.0)
        if res is None:
            return {"ok": False, "reason": "designate timeout"}
        return {"ok": bool(res.accepted), "reason": res.reason, "designation_seq": int(res.designation_seq)}

    def _arm(self, track_id: int) -> dict[str, Any]:
        req = self.RequestArmTakeoff.Request()
        req.track_id = track_id
        if not self.cli_arm.wait_for_service(timeout_sec=2.0):
            return {"ok": False, "reason": "arm service unavailable"}
        res = self._wait_future(self.cli_arm.call_async(req), 3.0)
        if res is None:
            return {"ok": False, "reason": "arm timeout"}
        return {"ok": bool(res.accepted), "reason": res.reason, "mode": int(res.mode)}

    def _abort(self, track_id: int) -> dict[str, Any]:
        msg = self.OperatorCommand()
        msg.command = 3
        msg.track_id = track_id
        msg.note = "operator panel abort"
        self.pub_op.publish(msg)
        return {"ok": True, "reason": "abort published (command=3)"}

    def _mock_dispatch(self, path: str, payload: dict[str, Any]) -> dict[str, Any]:
        cls = int(payload.get("classification", 1))
        if path == "/api/designate":
            if cls in (2, 3, 4):
                return {"ok": False, "reason": "class not engageable (bird/friendly/person)"}
            STATE.update(track_id=int(payload.get("track_id") or 42), mode=1, reason="designated")
            return {"ok": True, "reason": "designated (mock)"}
        if path == "/api/arm":
            if STATE.snapshot().get("mode", 0) < 1:
                return {"ok": False, "reason": "no target designation; arm/takeoff inhibited"}
            STATE.update(mode=2, effector_arm=True, reason="armed (mock)")
            return {"ok": True, "reason": "armed (mock)"}
        if path == "/api/abort":
            STATE.update(mode=6, effector_arm=False, locked=False, reason="operator abort")
            return {"ok": True, "reason": "abort (mock)"}
        return {"ok": False, "reason": "unknown command"}


ROS = RosBridge()


def mock_tick() -> None:
    import itertools
    import time

    cycle = itertools.cycle(
        [
            {"classification": 1, "quality": 0.86, "locked": True, "label": "DRONE", "color": (0, 212, 255)},
            {"classification": 2, "quality": 0.41, "locked": False, "label": "BIRD", "color": (245, 197, 66)},
        ]
    )
    while True:
        item = next(cycle)
        STATE.update(
            classification=item["classification"],
            quality=item["quality"],
            locked=item["locked"],
            nis=4.2 if item["locked"] else 14.0,
            mock=True,
            site_clear=True,
        )
        STATE.set_bmp(placeholder_bmp(item["label"], item["color"]))
        time.sleep(2.0)


def serve(host: str, port: int) -> ThreadingHTTPServer:
    httpd = ThreadingHTTPServer((host, port), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd


def main(argv: Optional[list[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=8088)
    p.add_argument("--static-only", action="store_true", help="HTML + mock status, no ROS")
    args = p.parse_args(argv)

    httpd = serve(args.host, args.port)
    print(f"operator panel http://127.0.0.1:{args.port}/  layout /foxglove_layout.json")

    if args.static_only:
        STATE.mock = True
        STATE.update(mock=True, site_clear=True, mode=0)
        mock_tick()
        return 0

    import rclpy
    from rclpy.node import Node

    rclpy.init()
    node = Node("cuas_operator_panel")
    ROS.attach(node)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
    httpd.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
