#!/usr/bin/env python3
"""SIL recorder: COP snapshot + ground track table → MCAP, SHA-256 sidecar on stop.

Subscribe to /cuas/ground/tracks and /cuas/ground/status. If http_port > 0,
also poll GET /api/status so the sealed snapshot is the operator COP JSON.
"""

from __future__ import annotations

import sys
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any, Optional

_SCRIPT_DIR = Path(__file__).resolve().parent
_PKG_DIR = _SCRIPT_DIR.parent
for _p in (_SCRIPT_DIR, _PKG_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

try:
    from cuas_bringup.cop_mcap import (  # noqa: E402
        CopMcapWriter,
        LEGAL_BANNER,
        snapshot_from_status,
        track_row_from_mapping,
        track_table_payload,
    )
except ImportError:  # installed next to this script
    from cop_mcap import (  # type: ignore  # noqa: E402
        CopMcapWriter,
        LEGAL_BANNER,
        snapshot_from_status,
        track_row_from_mapping,
        track_table_payload,
    )


def _vec3(msg_seq: Any) -> list[float]:
    return [float(msg_seq[0]), float(msg_seq[1]), float(msg_seq[2])]


def _stamp_ns(msg: Any) -> int:
    s = msg.header.stamp
    return int(s.sec) * 1_000_000_000 + int(s.nanosec)


def _track_msg_row(t: Any) -> dict[str, Any]:
    return track_row_from_mapping(
        {
            "track_id": int(t.track_id),
            "operator_class": int(t.operator_class),
            "classification": int(t.classification),
            "snr_db": float(t.snr_db),
            "designated": bool(t.designated),
            "position": _vec3(t.state.position),
            "velocity": _vec3(t.state.velocity),
            "quality": int(t.quality),
            "age_since_plot_s": float(t.age_since_plot_s),
            "engage_ok": bool(t.engage_ok),
            "source": t.source,
        }
    )


def _status_map(msg: Any) -> dict[str, Any]:
    return {
        "designated": bool(msg.designated),
        "designated_track_id": int(msg.designated_track_id),
        "designation_seq": int(msg.designation_seq),
        "engage_authorized": bool(msg.engage_authorized),
        "abort_latched": bool(msg.abort_latched),
        "inhibit_people": bool(msg.inhibit_people),
        "inhibit_ground": bool(msg.inhibit_ground),
        "inhibit_latched": bool(msg.inhibit_latched),
        "site_clear": bool(msg.site_clear),
        "deadman_ok": bool(msg.deadman_ok),
        "arm_requested": bool(msg.arm_requested),
        "operator_class": int(msg.operator_class),
        "radar_source": msg.radar_source,
        "air_mode": int(msg.air_mode),
        "air_mode_name": msg.air_mode_name,
        "lock_quality": float(msg.lock_quality),
        "seeker_locked": bool(msg.seeker_locked),
        "seeker_track_id": int(msg.seeker_track_id),
        "seeker_az_rad": float(msg.seeker_az_rad),
        "seeker_el_rad": float(msg.seeker_el_rad),
        "abort_note": msg.abort_note,
        "legal_banner": msg.legal_banner or LEGAL_BANNER,
        "fire_ok": False,
        "effector_arm": False,
    }


def _canister_map(msg: Any) -> dict[str, Any]:
    return {
        "phase": int(msg.phase),
        "phase_id": int(msg.phase),
        "phase_name": msg.phase_name,
        "gps_ok": bool(msg.gps_ok),
        "att_ok": bool(msg.att_ok),
        "hatch_open": bool(msg.hatch_open),
        "airborne": bool(msg.airborne),
        "reason": msg.reason,
    }


def _fetch_cop(url: str, timeout: float = 0.3) -> Optional[bytes]:
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            if resp.status != 200:
                return None
            return resp.read()
    except (urllib.error.URLError, TimeoutError, OSError, ValueError):
        return None


def main() -> int:
    import rclpy
    from cuas_msgs.msg import CanisterStatus, GroundStationStatus, RadarTrackArray
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    qos_rel = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
    )
    qos_can = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
    )

    class CopMcapNode(Node):
        def __init__(self) -> None:
            super().__init__("cop_mcap_recorder")
            self.declare_parameter("output_dir", "/tmp/cuas_mcap")
            self.declare_parameter("case_id", "cuas-sil")
            self.declare_parameter("http_host", "127.0.0.1")
            self.declare_parameter("http_port", 0)
            self.declare_parameter("rate_hz", 10.0)

            output_dir = self.get_parameter("output_dir").get_parameter_value().string_value
            case_id = self.get_parameter("case_id").get_parameter_value().string_value
            host = self.get_parameter("http_host").get_parameter_value().string_value
            port_val = self.get_parameter("http_port").value
            try:
                port = int(port_val)
            except (TypeError, ValueError):
                port = 0
            hz = float(self.get_parameter("rate_hz").value)
            hz = min(20.0, max(1.0, hz))

            self._http_url = f"http://{host}:{port}/api/status" if port > 0 else ""
            bag = Path(output_dir) / f"{case_id}.mcap"
            self._writer = CopMcapWriter(
                bag,
                case_id=case_id,
                sil_profile=case_id,
                extra_metadata={"http_url": self._http_url or "ros-synthesized"},
            )
            self._tracks: list[dict[str, Any]] = []
            self._radar_source = ""
            self._status: Optional[dict[str, Any]] = None
            self._canister: Optional[dict[str, Any]] = None
            self._track_stamp_ns = 0
            self._sealed = False

            self.create_subscription(RadarTrackArray, "/cuas/ground/tracks", self._on_tracks, qos_rel)
            self.create_subscription(
                GroundStationStatus, "/cuas/ground/status", self._on_status, qos_rel
            )
            self.create_subscription(CanisterStatus, "/cuas/canister/status", self._on_canister, qos_can)
            period = 1.0 / hz
            self.create_timer(period, self._tick)
            self.get_logger().info(
                "COP MCAP recorder %s case=%s http=%s (SHA-256 sidecar on stop; no EMP internals)"
                % (bag, case_id, self._http_url or "off")
            )

        def _on_tracks(self, msg: RadarTrackArray) -> None:
            self._tracks = [_track_msg_row(t) for t in msg.tracks]
            self._radar_source = msg.radar_source
            self._track_stamp_ns = _stamp_ns(msg)

        def _on_status(self, msg: GroundStationStatus) -> None:
            self._status = _status_map(msg)

        def _on_canister(self, msg: CanisterStatus) -> None:
            self._canister = _canister_map(msg)

        def _tick(self) -> None:
            if self._sealed or not self._tracks:
                return
            ts = self._track_stamp_ns or None
            table = track_table_payload(self._tracks, self._radar_source, ts)
            self._writer.write_tracks(table, ts)
            raw = _fetch_cop(self._http_url) if self._http_url else None
            if raw:
                self._writer.write_snapshot(raw, ts)
                return
            if self._status is None:
                return
            snap = snapshot_from_status(self._status, self._tracks, self._canister, ts)
            if self._radar_source:
                snap["radar_source"] = self._radar_source
            self._writer.write_snapshot(snap, ts)

        def seal_and_close(self) -> None:
            if self._sealed:
                return
            self._sealed = True
            try:
                result = self._writer.close_and_seal()
            except Exception as exc:  # noqa: BLE001 — last-chance log on SIGINT
                self.get_logger().error("COP MCAP seal failed: %s" % exc)
                return
            self.get_logger().info(
                "sealed %s sha256=%s sidecar=%s snapshots=%d track_tables=%d"
                % (
                    result.mcap_path,
                    result.sha256,
                    result.sidecar_path,
                    self._writer.snapshot_count,
                    self._writer.track_count,
                )
            )

    rclpy.init()
    node = CopMcapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.seal_and_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
