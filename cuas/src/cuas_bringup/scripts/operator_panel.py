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
CLASS_FROM_NAME = {
    "unknown": 0,
    "drone": 1,
    "uas": 1,
    "bird": 2,
    "friendly": 3,
    "person": 4,
}


# Envelope is km/h; convert once. Loops use m/s.
KMH_TO_MPS = 1000.0 / 3600.0
INTERCEPTOR_VMIN_MPS = 400.0 * KMH_TO_MPS
INTERCEPTOR_VMAX_MPS = 600.0 * KMH_TO_MPS
INTERCEPTOR_CRUISE_MPS = 500.0 * KMH_TO_MPS
TARGET_VMAX_MPS = 800.0 * KMH_TO_MPS
T_GO_MAX_S = 60.0
SITE_FENCE_M = 2000.0


def _dot(a: list[float], b: list[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _sub(a: list[float], b: list[float]) -> list[float]:
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _add(a: list[float], b: list[float]) -> list[float]:
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]


def _scale(a: list[float], s: float) -> list[float]:
    return [a[0] * s, a[1] * s, a[2] * s]


def _norm(a: list[float]) -> float:
    return (_dot(a, a)) ** 0.5


def _earliest_t(a: float, b: float, c: float, t_max: float) -> Optional[float]:
    def accept(t: float) -> Optional[float]:
        if t != t or t < -1e-6 or t > t_max:
            return None
        return max(0.0, t)

    if abs(a) < 1e-8:
        if abs(b) < 1e-9:
            return 0.0 if abs(c) < 1e-9 else None
        return accept(-c / b)
    disc = b * b - 4.0 * a * c
    if disc < 0.0:
        return None
    s = disc**0.5
    t1 = accept((-b - s) / (2.0 * a))
    t2 = accept((-b + s) / (2.0 * a))
    if t1 is not None and t2 is not None:
        return min(t1, t2)
    return t1 if t1 is not None else t2


def solve_lead_intercept(
    interceptor_p: list[float],
    target_p: list[float],
    target_v: list[float],
    *,
    v_min: float = INTERCEPTOR_VMIN_MPS,
    v_max: float = INTERCEPTOR_VMAX_MPS,
    cruise: float = INTERCEPTOR_CRUISE_MPS,
    fence_m: float = SITE_FENCE_M,
) -> dict[str, Any]:
    """Collision-triangle lead intercept. Speeds are m/s."""
    out: dict[str, Any] = {
        "feasible": False,
        "n": 0.0,
        "e": 0.0,
        "d": 0.0,
        "t_go_s": 0.0,
        "interceptor_mps": 0.0,
        "target_mps": _norm(target_v),
        "track_id": 0,
        "reason": "init",
    }
    vt = out["target_mps"]
    if vt > TARGET_VMAX_MPS + 1e-6:
        out["reason"] = "too fast"
        return out
    v_max = max(1.0, v_max)
    v_min = min(max(1.0, v_min), v_max)
    cruise = min(max(cruise, v_min), v_max)
    r = _sub(target_p, interceptor_p)
    best_out: Optional[dict[str, Any]] = None
    any_hit = False
    for v_i in (cruise, v_max, v_min):
        a = _dot(target_v, target_v) - v_i * v_i
        b = 2.0 * _dot(r, target_v)
        c = _dot(r, r)
        t = _earliest_t(a, b, c, T_GO_MAX_S)
        if t is None:
            continue
        pip = _add(target_p, _scale(target_v, t))
        cand = dict(out)
        cand.update(
            feasible=True,
            n=pip[0],
            e=pip[1],
            d=pip[2],
            t_go_s=t,
            interceptor_mps=v_i,
            reason="lead intercept",
        )
        any_hit = True
        if (pip[0] ** 2 + pip[1] ** 2) ** 0.5 <= fence_m:
            return cand
        if best_out is None or t < best_out["t_go_s"]:
            best_out = cand
    if any_hit and best_out is not None:
        best_out["feasible"] = False
        best_out["reason"] = "outside geofence"
        return best_out
    range_m = _norm(r)
    out["reason"] = "too far" if range_m / v_max > T_GO_MAX_S else "wrong heading"
    return out


def intercept_from_status(st: dict[str, Any]) -> dict[str, Any]:
    tracks = list(st.get("tracks") or [])
    tgt = None
    des_id = int(st.get("track_id") or 0) if st.get("designated") else 0
    if des_id:
        tgt = next((t for t in tracks if int(t.get("track_id") or 0) == des_id), None)
    if tgt is None:
        tgt = next((t for t in tracks if str(t.get("class") or "") == "drone"), None)
    own = st.get("ownship") or {}
    own_p = [float(own.get("n") or 0), float(own.get("e") or 0), float(own.get("d") or 0)]
    if tgt is None:
        return {
            "feasible": False,
            "n": 0.0,
            "e": 0.0,
            "d": 0.0,
            "t_go_s": 0.0,
            "interceptor_mps": 0.0,
            "target_mps": 0.0,
            "track_id": 0,
            "reason": "no track",
        }
    pip = solve_lead_intercept(
        own_p,
        [float(tgt.get("n") or 0), float(tgt.get("e") or 0), float(tgt.get("d") or 0)],
        [float(tgt.get("vn") or 0), float(tgt.get("ve") or 0), float(tgt.get("vd") or 0)],
        fence_m=float((st.get("site") or {}).get("ring_m") or SITE_FENCE_M),
    )
    pip["track_id"] = int(tgt.get("track_id") or 0)
    return pip


def class_id(payload: dict[str, Any], default: int = 1) -> int:
    raw = payload.get("classification", default)
    if isinstance(raw, str):
        return CLASS_FROM_NAME.get(raw.strip().lower(), default)
    try:
        return int(raw)
    except (TypeError, ValueError):
        return default

SHARE_CANDIDATES = [
    Path(__file__).resolve().parent.parent / "operator",
    Path("/opt/ros/jazzy/share/cuas_bringup/operator"),
]

COP_CANDIDATES = [
    Path(__file__).resolve().parents[3] / "ground_ui",
    Path(__file__).resolve().parent.parent / "operator",
    Path("/opt/ros/jazzy/share/cuas_bringup/operator"),
]


def cop_dir() -> Path:
    for c in COP_CANDIDATES:
        if (c / "index.html").is_file() or (c / "operator_panel.html").is_file():
            return c
    return SHARE_CANDIDATES[0]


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
            "air_mode": "IDLE",
            "air_mode_id": 0,
            "track_id": 0,
            "reason": "",
            "inhibit_people": False,
            "inhibit_ground": False,
            "site_clear": False,
            "effector_arm": False,
            "seeker_image_topic": "/cuas/seeker/image",
            "mock": False,
            "designated": False,
            "engage_authorized": False,
            "arm_requested": False,
            "abort_latched": False,
            "lock_quality": 0.0,
            "seeker_locked": False,
            "legal_banner": "NET/INERT — no EMP/HPM",
            "radar_source": "synthetic",
            "kill_latched": False,
            "intercept": {
                "phase": "idle",
                "track_id": 0,
                "sil": False,
                "guidance": "none",
                "reason": "",
            },
            "canister": {
                "phase": "STOWED",
                "phase_id": 0,
                "gps_ok": False,
                "att_ok": False,
                "hatch_open": False,
                "airborne": False,
                "reason": "stowed",
            },
            "site": {"lat": 41.3915, "lon": -74.6872, "name": "SITE-1", "ring_m": 2000},
            "ownship": {
                "valid": False,
                "n": 0.0,
                "e": 0.0,
                "d": -2.0,
                "vn": 0.0,
                "ve": 0.0,
                "vd": 0.0,
                "yaw": 0.0,
            },
            "tracks": [],
            "assets": [
                {
                    "id": "eagle-1",
                    "callsign": "EAGLE-1",
                    "kind": "striker",
                    "status": "standby",
                    "n": 2,
                    "e": -8,
                    "d": -2,
                    "heading": 0,
                    "speed_kmh": 0,
                    "alt_m": 2,
                    "link_pct": 94,
                },
                {
                    "id": "eagle-2",
                    "callsign": "EAGLE-2",
                    "kind": "striker",
                    "status": "standby",
                    "n": -18,
                    "e": 12,
                    "d": -2,
                    "heading": 40,
                    "speed_kmh": 0,
                    "alt_m": 2,
                    "link_pct": 91,
                },
                {
                    "id": "scout-1",
                    "callsign": "SCOUT-1",
                    "kind": "scout",
                    "status": "overwatch",
                    "n": 28,
                    "e": -24,
                    "d": -160,
                    "heading": 200,
                    "speed_kmh": 55,
                    "alt_m": 160,
                    "link_pct": 86,
                },
            ],
        }

    def snapshot(self) -> dict[str, Any]:
        modes = [
            "IDLE",
            "DESIGNATED",
            "MIDCOURSE",
            "COAST_UPLINK",
            "TERMINAL",
            "ENGAGE_WINDOW",
            "ABORT",
            "RTB",
            "COAST_SEEKER",
            "REACQUIRE",
        ]
        with self.lock:
            s = dict(self.status)
        mode = int(s.get("mode") or 0)
        s["air_mode"] = modes[mode] if 0 <= mode < len(modes) else str(s.get("air_mode") or "IDLE")
        s["air_mode_id"] = mode
        s["lock_quality"] = float(s.get("quality") or s.get("lock_quality") or 0)
        s["seeker_locked"] = bool(s.get("locked") or s.get("seeker_locked"))
        s["seeker_track_id"] = int(s.get("track_id") or 0)
        s["legal_banner"] = s.get("legal_banner") or "NET/INERT — no EMP/HPM"
        s.setdefault(
            "intercept",
            {"phase": "idle", "track_id": 0, "sil": False, "guidance": "none", "reason": ""},
        )
        inter = dict(s.get("intercept") or {})
        kill = bool(s.get("kill_latched"))
        mock_ix = inter.get("phase") in ("closing", "kill")
        if kill or mode == 5:
            inter["phase"] = "kill"
            inter["guidance"] = "seeker-los"
        elif mock_ix:
            inter.setdefault("guidance", "seeker-los" if inter.get("phase") == "kill" else "radar-pn")
        elif mode in (4, 8, 9):
            inter["phase"] = "handover"
            inter["guidance"] = "seeker-los"
            inter["track_id"] = int(s.get("track_id") or 0)
        elif mode in (2, 3):
            inter["phase"] = "midcourse"
            inter["guidance"] = "radar-pn"
            inter["track_id"] = int(s.get("track_id") or 0)
        else:
            inter["phase"] = "idle"
            inter["guidance"] = "none"
        s["intercept"] = inter
        s["intercept_point"] = intercept_from_status(s)
        return s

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
        cop = cop_dir()
        if path in ("/", "/index.html", "/operator_panel.html"):
            html = cop / "index.html"
            if not html.is_file():
                html = root / "operator_panel.html"
            self._send(200, html.read_bytes(), "text/html; charset=utf-8")
            return
        if path.startswith("/dist/"):
            f = cop / path.lstrip("/")
            if f.is_file():
                ctype = "text/javascript" if f.suffix == ".js" else "application/octet-stream"
                self._send(200, f.read_bytes(), ctype)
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
        try:
            result = ROS.dispatch(path, payload)
        except Exception as exc:
            result = {"ok": False, "reason": str(exc)}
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
        from cuas_msgs.msg import (
            CanisterStatus,
            KinematicState,
            MissionMode,
            OperatorCommand,
            OwnshipState,
            RadarTrackArray,
            SafetyInhibits,
            SeekerMeasurement,
            TargetDesignation,
        )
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
        node.create_subscription(RadarTrackArray, "/cuas/ground/tracks", self._on_tracks, qos_rel)
        node.create_subscription(OwnshipState, "/cuas/px4/ownship", self._on_ownship, qos_be)
        node.create_subscription(TargetDesignation, "/cuas/ground/target_designation", self._on_desig, qos_rel)
        node.create_subscription(Image, "/camera/image_raw", self._on_raw, qos_be)
        node.create_subscription(CanisterStatus, "/cuas/canister/status", self._on_canister, qos_rel)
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

    def _on_tracks(self, msg: Any) -> None:
        names = {0: "unknown", 1: "drone", 2: "bird", 3: "friendly", 4: "person"}
        tracks = []
        for t in msg.tracks:
            pos = list(t.state.position)
            vel = list(t.state.velocity)
            qmap = {0: "confirmed", 1: "coasting", 2: "lost"}
            tracks.append(
                {
                    "track_id": int(t.track_id),
                    "class": names.get(int(t.operator_class or t.classification), "unknown"),
                    "radar_class": names.get(int(t.classification), "unknown"),
                    "snr_db": float(t.snr_db),
                    "designated": bool(t.designated),
                    "n": float(pos[0]) if pos else 0.0,
                    "e": float(pos[1]) if len(pos) > 1 else 0.0,
                    "d": float(pos[2]) if len(pos) > 2 else 0.0,
                    "vn": float(vel[0]) if vel else 0.0,
                    "ve": float(vel[1]) if len(vel) > 1 else 0.0,
                    "vd": float(vel[2]) if len(vel) > 2 else 0.0,
                    "quality": qmap.get(int(t.quality), "confirmed"),
                    "age_s": float(t.age_since_plot_s),
                }
            )
        STATE.update(tracks=tracks, radar_source=str(msg.radar_source or "synthetic"))

    def _on_ownship(self, msg: Any) -> None:
        pos = list(msg.state.position)
        vel = list(msg.state.velocity)
        STATE.update(
            ownship={
                "valid": True,
                "n": float(pos[0]) if pos else 0.0,
                "e": float(pos[1]) if len(pos) > 1 else 0.0,
                "d": float(pos[2]) if len(pos) > 2 else 0.0,
                "vn": float(vel[0]) if vel else 0.0,
                "ve": float(vel[1]) if len(vel) > 1 else 0.0,
                "vd": float(vel[2]) if len(vel) > 2 else 0.0,
                "yaw": float(msg.yaw),
            }
        )

    def _on_desig(self, msg: Any) -> None:
        STATE.update(
            designated=True,
            track_id=int(msg.track_id),
            engage_authorized=bool(msg.engage_authorized),
            designation_seq=int(msg.designation_seq),
        )

    def _on_canister(self, msg: Any) -> None:
        STATE.update(
            canister={
                "phase": str(msg.phase_name or "STOWED"),
                "phase_id": int(msg.phase),
                "gps_ok": bool(msg.gps_ok),
                "att_ok": bool(msg.att_ok),
                "hatch_open": bool(msg.hatch_open),
                "airborne": bool(msg.airborne),
                "reason": str(msg.reason or ""),
            }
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
        if path == "/api/fire":
            return self._fire(track_id)
        if path == "/api/reset":
            return self._reset()
        if path == "/api/deadman":
            STATE.update(deadman_ok=bool(payload.get("held")))
            return {"ok": True, "reason": "deadman"}
        if path == "/api/inhibit":
            STATE.update(
                inhibit_people=bool(payload.get("people", False)),
                inhibit_ground=bool(payload.get("ground", False)),
                inhibit_latched=bool(payload.get("latch", True)),
            )
            return {"ok": True, "reason": "inhibit"}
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
        req.classification = class_id(payload, 1)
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
        if res.accepted:
            STATE.update(
                designated=True,
                track_id=track_id,
                engage_authorized=bool(payload.get("engage_authorized", True)),
                designation_seq=int(res.designation_seq),
            )
        return {"ok": bool(res.accepted), "reason": res.reason, "designation_seq": int(res.designation_seq)}

    def _arm(self, track_id: int) -> dict[str, Any]:
        lead = intercept_from_status(STATE.snapshot())
        if not lead.get("feasible"):
            return {
                "ok": False,
                "reason": "kinematic intercept infeasible: " + str(lead.get("reason") or ""),
            }
        req = self.RequestArmTakeoff.Request()
        req.track_id = track_id
        if not self.cli_arm.wait_for_service(timeout_sec=2.0):
            return {"ok": False, "reason": "arm service unavailable"}
        res = self._wait_future(self.cli_arm.call_async(req), 3.0)
        if res is None:
            return {"ok": False, "reason": "arm timeout"}
        if res.accepted:
            STATE.update(arm_requested=True, effector_arm=True)
        return {"ok": bool(res.accepted), "reason": res.reason, "mode": int(res.mode)}

    def _abort(self, track_id: int) -> dict[str, Any]:
        msg = self.OperatorCommand()
        msg.command = 3
        msg.track_id = track_id
        msg.note = "operator panel abort"
        self.pub_op.publish(msg)
        return {"ok": True, "reason": "abort published (command=3)"}

    def _begin_intercept(self, track_id: int, sil: bool, reason: str) -> None:
        STATE.update(
            intercept={
                "phase": "closing",
                "track_id": track_id,
                "sil": sil,
                "reason": reason,
            }
        )

        def _kill() -> None:
            snap = STATE.snapshot()
            inter = dict(snap.get("intercept") or {})
            if inter.get("phase") != "closing":
                return
            inter["phase"] = "kill"
            STATE.update(intercept=inter)

        threading.Timer(2.4, _kill).start()

    def _reset(self) -> dict[str, Any]:
        try:
            import urllib.request

            req = urllib.request.Request(
                "http://127.0.0.1:8090/api/reset",
                data=b"{}",
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            urllib.request.urlopen(req, timeout=2).read()
        except Exception:
            pass
        if self.pub_op is not None and self.OperatorCommand is not None:
            msg = self.OperatorCommand()
            msg.command = 9
            msg.note = "SIL reset"
            self.pub_op.publish(msg)
        STATE.update(
            designated=False,
            engage_authorized=False,
            arm_requested=False,
            abort_latched=False,
            effector_arm=False,
            locked=False,
            seeker_locked=False,
            mode=0,
            air_mode="IDLE",
            air_mode_id=0,
            track_id=0,
            reason="reset",
            kill_latched=False,
            intercept={"phase": "idle", "track_id": 0, "sil": False, "guidance": "none", "reason": ""},
            canister={
                "phase": "STOWED",
                "phase_id": 0,
                "gps_ok": False,
                "att_ok": False,
                "hatch_open": False,
                "airborne": False,
                "reason": "stowed",
            },
        )
        return {"ok": True, "reason": "reset"}

    def _fire(self, track_id: int) -> dict[str, Any]:
        snap = STATE.snapshot()
        cls = int(snap.get("classification") or 0)
        class_name = str(snap.get("classification") or "")
        if class_name == "bird":
            cls = 2
        if class_name == "person":
            cls = 4
        if class_name == "drone":
            cls = 1
        if snap.get("abort_latched"):
            return {"ok": False, "reason": "abort latched"}
        if not snap.get("designated"):
            return {"ok": False, "reason": "pre-launch TargetDesignation required"}
        if cls == 2:
            return {"ok": False, "reason": "bird no-fire; track kept"}
        if cls == 4:
            return {"ok": False, "reason": "person inhibit"}
        if cls != 1:
            return {"ok": False, "reason": "only drone class may fire"}
        if int(snap.get("mode") or 0) < 1 and not snap.get("arm_requested"):
            return {"ok": False, "reason": "arm required before fire"}
        if snap.get("inhibit_people") or snap.get("inhibit_ground"):
            return {"ok": False, "reason": "fire inhibited"}
        lead = intercept_from_status(snap)
        if not lead.get("feasible"):
            return {
                "ok": False,
                "reason": "kinematic intercept infeasible: " + str(lead.get("reason") or ""),
            }
        locked = bool(snap.get("locked") or snap.get("seeker_locked"))
        if not locked:
            return {"ok": False, "reason": "lock required for live FIRE (net/inert)"}
        msg = self.OperatorCommand()
        msg.command = 6
        msg.track_id = track_id
        msg.note = "HITL fire net/inert"
        self.pub_op.publish(msg)
        STATE.update(kill_latched=True)
        self._begin_intercept(track_id, sil=False, reason="fire (net/inert)")
        return {"ok": True, "reason": "fire published (command=6, net/inert)", "intercept": True}

    def _mock_dispatch(self, path: str, payload: dict[str, Any]) -> dict[str, Any]:
        cls = class_id(payload, 1)
        if path == "/api/designate":
            if cls in (2, 3, 4):
                return {"ok": False, "reason": "class not engageable (bird/friendly/person)"}
            STATE.update(
                track_id=int(payload.get("track_id") or 42),
                mode=1,
                designated=True,
                engage_authorized=True,
                classification=cls,
                designation_seq=1,
                reason="designated",
            )
            return {"ok": True, "reason": "designated (mock)"}
        if path == "/api/arm":
            if STATE.snapshot().get("mode", 0) < 1:
                return {"ok": False, "reason": "no target designation; arm/takeoff inhibited"}
            STATE.update(mode=2, effector_arm=True, arm_requested=True, reason="armed (mock)")
            return {"ok": True, "reason": "armed (mock)"}
        if path == "/api/abort":
            STATE.update(
                mode=6,
                effector_arm=False,
                locked=False,
                abort_latched=True,
                arm_requested=False,
                reason="operator abort",
            )
            return {"ok": True, "reason": "abort (mock)"}
        if path == "/api/fire":
            snap = STATE.snapshot()
            if snap.get("abort_latched"):
                return {"ok": False, "reason": "abort latched"}
            raw_cls = snap.get("classification")
            default_cls = (
                CLASS_FROM_NAME.get(str(raw_cls), 1)
                if isinstance(raw_cls, str)
                else int(raw_cls or 1)
            )
            cls = class_id(payload, default_cls)
            if cls in (2, 3, 4):
                return {"ok": False, "reason": "class not engageable (bird/friendly/person)"}
            if int(snap.get("mode") or 0) < 2:
                return {"ok": False, "reason": "fire inhibited"}
            tid = int(payload.get("track_id") or snap.get("track_id") or 42)
            self._begin_intercept(tid, sil=True, reason="sil intercept (mock net/inert)")
            STATE.update(reason="sil intercept (mock net/inert)")
            return {"ok": True, "reason": "sil intercept (mock net/inert)", "sil_intercept": True, "intercept": True}
        if path == "/api/reset":
            STATE.update(
                designated=False,
                engage_authorized=False,
                arm_requested=False,
                abort_latched=False,
                effector_arm=False,
                locked=False,
                mode=0,
                air_mode="IDLE",
                reason="reset",
                kill_latched=False,
                intercept={
                    "phase": "idle",
                    "track_id": 0,
                    "sil": False,
                    "guidance": "none",
                    "reason": "",
                },
            )
            return {"ok": True, "reason": "reset"}
        if path == "/api/deadman":
            STATE.update(deadman_ok=bool(payload.get("held", True)))
            return {"ok": True, "reason": "deadman (mock)"}
        if path == "/api/inhibit":
            STATE.update(
                inhibit_people=bool(payload.get("people", False)),
                inhibit_latched=bool(payload.get("latch", True)),
            )
            return {"ok": True, "reason": "inhibit (mock)"}
        return {"ok": False, "reason": "unknown command"}


ROS = RosBridge()


def mock_tick() -> None:
    import itertools
    import time

    cycle = itertools.cycle(
        [
            {"classification": 1, "quality": 0.86, "locked": False, "label": "DRONE", "color": (0, 212, 255)},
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
            tracks=[
                {
                    "track_id": 42,
                    "class": "drone",
                    "radar_class": "drone",
                    "snr_db": 18,
                    "designated": False,
                    "n": 80,
                    "e": 2,
                    "d": -20,
                    "vn": -12,
                    "ve": 0,
                    "vd": 0,
                },
                {
                    "track_id": 7,
                    "class": "bird",
                    "radar_class": "bird",
                    "snr_db": 11,
                    "designated": False,
                    "n": 60,
                    "e": 40,
                    "d": -15,
                    "vn": 2,
                    "ve": 8,
                    "vd": 0,
                },
                {
                    "track_id": 99,
                    "class": "person",
                    "radar_class": "person",
                    "snr_db": 6,
                    "designated": False,
                    "n": 30,
                    "e": -10,
                    "d": -1,
                    "vn": 0,
                    "ve": 0,
                    "vd": 0,
                },
            ],
        )
        STATE.set_bmp(placeholder_bmp(item["label"], item["color"]))
        time.sleep(2.0)


def serve(host: str, port: int) -> ThreadingHTTPServer:
    httpd = ThreadingHTTPServer((host, port), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd


def parse_panel_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=8088)
    p.add_argument("--static-only", action="store_true", help="HTML + mock status, no ROS")
    args, _unknown = p.parse_known_args(argv)  # ignore --ros-args if launched as a Node
    return args


def main(argv: Optional[list[str]] = None) -> int:
    args = parse_panel_args(argv)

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
