"""Record COP track table + snapshot to MCAP and SHA-256-seal the file.

The integrity hash lives in a sidecar (``*.sha256``), not inside the MCAP.
NIST IR 8387: hash as close to collection as possible and store it separately
so rewriting the bag cannot silently rewrite the seal. Chunk CRC is for bit-rot
detection only; it is not the legal hash.

Foxglove can open the JSON channels. Do not log EM internals.
"""

from __future__ import annotations

import hashlib
import json
import re
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Union

LEGAL_BANNER = "NET/INERT — no EMP/HPM"
SHA256_PLACEHOLDER = "see external manifest"
PROFILE = "cuas.cop.v1"
LIBRARY = "cuas_bringup.cop_mcap/1"
SNAPSHOT_TOPIC = "/cuas/cop/snapshot"
TRACKS_TOPIC = "/cuas/cop/tracks"
CASE_METADATA = "cuas.case"

CLASS_NAME = {
    0: "unknown",
    1: "drone",
    2: "bird",
    3: "friendly",
    4: "person",
}
QUALITY_NAME = {0: "confirmed", 1: "coasting", 2: "lost"}

_SAFE_CASE = re.compile(r"[^A-Za-z0-9._-]+")

_SNAPSHOT_SCHEMA = json.dumps(
    {
        "type": "object",
        "title": "cuas.CopSnapshot",
        "description": "Ground COP GET /api/status body (or ROS-synthesized equivalent).",
        "properties": {
            "designated": {"type": "boolean"},
            "track_id": {"type": "integer"},
            "legal_banner": {"type": "string"},
            "tracks": {"type": "array"},
        },
    }
).encode()

_TRACKS_SCHEMA = json.dumps(
    {
        "type": "object",
        "title": "cuas.TrackTable",
        "description": "Ground radar track table (COP left rail).",
        "properties": {
            "radar_source": {"type": "string"},
            "stamp_ns": {"type": "integer"},
            "tracks": {"type": "array"},
        },
    }
).encode()


def safe_case_id(case_id: str) -> str:
    cleaned = _SAFE_CASE.sub("-", (case_id or "").strip())[:80]
    return cleaned or "cuas-sil"


def json_dumps(obj: Any) -> bytes:
    return json.dumps(obj, separators=(",", ":"), ensure_ascii=False).encode("utf-8")


def now_ns() -> int:
    return time.time_ns()


def class_name(code: int) -> str:
    return CLASS_NAME.get(int(code), "unknown")


def quality_name(code: int) -> str:
    return QUALITY_NAME.get(int(code), "confirmed")


def sha256_file(path: Union[str, Path], chunk: int = 1024 * 1024) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as fh:
        while True:
            buf = fh.read(chunk)
            if not buf:
                break
            digest.update(buf)
    return digest.hexdigest()


def seal_path_for(mcap_path: Union[str, Path]) -> Path:
    p = Path(mcap_path)
    return p.with_name(p.name + ".sha256") if p.suffix == ".mcap" else p.with_suffix(p.suffix + ".sha256")


def write_seal(mcap_path: Union[str, Path], digest: Optional[str] = None) -> Path:
    """Write GNU sha256sum sidecar next to the MCAP. Hash is not stored in-file."""
    mcap = Path(mcap_path)
    if not mcap.is_file():
        raise FileNotFoundError(mcap)
    hexdigest = digest or sha256_file(mcap)
    sidecar = seal_path_for(mcap)
    sidecar.write_text(f"{hexdigest}  {mcap.name}\n", encoding="utf-8")
    return sidecar


def read_seal(sidecar: Union[str, Path]) -> str:
    line = Path(sidecar).read_text(encoding="utf-8").splitlines()[0]
    return line.split()[0]


def verify_seal(mcap_path: Union[str, Path], sidecar: Optional[Union[str, Path]] = None) -> bool:
    mcap = Path(mcap_path)
    side = Path(sidecar) if sidecar is not None else seal_path_for(mcap)
    if not mcap.is_file() or not side.is_file():
        return False
    return read_seal(side) == sha256_file(mcap)


def mcap_paths(output_dir: Union[str, Path], case_id: str) -> tuple[Path, Path]:
    case = safe_case_id(case_id)
    mcap = Path(output_dir) / f"{case}.mcap"
    return mcap, seal_path_for(mcap)


def track_row_from_mapping(t: Mapping[str, Any]) -> dict[str, Any]:
    """Normalize a COP / ROS track into the COP left-rail row."""
    if "n" in t and "class" in t:
        return {
            "track_id": int(t["track_id"]),
            "class": str(t.get("class") or "unknown"),
            "radar_class": str(t.get("radar_class") or t.get("class") or "unknown"),
            "snr_db": float(t.get("snr_db") or 0.0),
            "designated": bool(t.get("designated")),
            "n": float(t.get("n") or 0.0),
            "e": float(t.get("e") or 0.0),
            "d": float(t.get("d") or 0.0),
            "vn": float(t.get("vn") or 0.0),
            "ve": float(t.get("ve") or 0.0),
            "vd": float(t.get("vd") or 0.0),
            "quality": str(t.get("quality") or "confirmed"),
            "age_s": float(t.get("age_s") or t.get("age_since_plot_s") or 0.0),
            "engage_ok": bool(t.get("engage_ok", t.get("class") == "drone")),
            "source": str(t.get("source") or ""),
        }
    pos = t.get("position") or (t.get("state") or {}).get("position") or [0.0, 0.0, 0.0]
    vel = t.get("velocity") or (t.get("state") or {}).get("velocity") or [0.0, 0.0, 0.0]
    op = int(t.get("operator_class", t.get("classification", 0)))
    radar = int(t.get("classification", op))
    return {
        "track_id": int(t.get("track_id") or 0),
        "class": class_name(op),
        "radar_class": class_name(radar),
        "snr_db": float(t.get("snr_db") or 0.0),
        "designated": bool(t.get("designated")),
        "n": float(pos[0]),
        "e": float(pos[1]),
        "d": float(pos[2]),
        "vn": float(vel[0]),
        "ve": float(vel[1]),
        "vd": float(vel[2]),
        "quality": quality_name(int(t.get("quality") or 0)),
        "age_s": float(t.get("age_since_plot_s") or t.get("age_s") or 0.0),
        "engage_ok": bool(t.get("engage_ok", op == 1)),
        "source": str(t.get("source") or ""),
    }


def track_table_payload(
    tracks: Iterable[Mapping[str, Any]],
    radar_source: str = "",
    stamp_ns: Optional[int] = None,
) -> dict[str, Any]:
    rows = [track_row_from_mapping(t) for t in tracks]
    return {
        "stamp_ns": int(stamp_ns if stamp_ns is not None else now_ns()),
        "radar_source": radar_source,
        "tracks": rows,
    }


def snapshot_from_status(
    status: Mapping[str, Any],
    tracks: Iterable[Mapping[str, Any]],
    canister: Optional[Mapping[str, Any]] = None,
    stamp_ns: Optional[int] = None,
) -> dict[str, Any]:
    table = track_table_payload(
        tracks,
        radar_source=str(status.get("radar_source") or ""),
        stamp_ns=stamp_ns,
    )
    banner = str(status.get("legal_banner") or LEGAL_BANNER)
    snap: dict[str, Any] = {
        "designated": bool(status.get("designated")),
        "track_id": int(status.get("track_id") or status.get("designated_track_id") or 0),
        "designation_seq": int(status.get("designation_seq") or 0),
        "engage_authorized": bool(status.get("engage_authorized")),
        "abort_latched": bool(status.get("abort_latched")),
        "inhibit_people": bool(status.get("inhibit_people")),
        "inhibit_ground": bool(status.get("inhibit_ground")),
        "inhibit_latched": bool(status.get("inhibit_latched")),
        "site_clear": bool(status.get("site_clear")),
        "deadman_ok": bool(status.get("deadman_ok")),
        "arm_requested": bool(status.get("arm_requested")),
        "classification": class_name(int(status.get("operator_class") or 0))
        if not isinstance(status.get("classification"), str)
        else str(status.get("classification")),
        "radar_source": table["radar_source"],
        "air_mode": str(status.get("air_mode_name") or status.get("air_mode") or "IDLE"),
        "air_mode_id": int(status.get("air_mode") or 0)
        if not isinstance(status.get("air_mode"), str)
        else int(status.get("air_mode_id") or 0),
        "lock_quality": float(status.get("lock_quality") or 0.0),
        "seeker_locked": bool(status.get("seeker_locked")),
        "seeker_track_id": int(status.get("seeker_track_id") or 0),
        "seeker_az_rad": float(status.get("seeker_az_rad") or 0.0),
        "seeker_el_rad": float(status.get("seeker_el_rad") or 0.0),
        "abort_note": str(status.get("abort_note") or ""),
        "legal_banner": banner,
        "fire_ok": bool(status.get("fire_ok")),
        "fire_blocked": not bool(status.get("fire_ok")),
        "effector_arm": bool(status.get("effector_arm")),
        "rtb_latched": bool(status.get("rtb_latched")),
        "tracks": table["tracks"],
    }
    if canister:
        snap["canister"] = {
            "phase": str(canister.get("phase_name") or canister.get("phase") or "STOWED"),
            "phase_id": int(canister.get("phase_id") or canister.get("phase") or 0)
            if not isinstance(canister.get("phase"), str)
            else int(canister.get("phase_id") or 0),
            "gps_ok": bool(canister.get("gps_ok")),
            "att_ok": bool(canister.get("att_ok")),
            "hatch_open": bool(canister.get("hatch_open")),
            "airborne": bool(canister.get("airborne")),
            "reason": str(canister.get("reason") or ""),
        }
    return snap


@dataclass(frozen=True)
class SealResult:
    mcap_path: Path
    sidecar_path: Path
    sha256: str

    def ok(self) -> bool:
        return verify_seal(self.mcap_path, self.sidecar_path)


class CopMcapWriter:
    """MCAP writer for COP JSON. Call close() (or close_and_seal()) exactly once."""

    def __init__(
        self,
        path: Union[str, Path],
        case_id: str = "cuas-sil",
        sil_profile: str = "",
        extra_metadata: Optional[Mapping[str, str]] = None,
    ) -> None:
        try:
            from mcap.writer import CompressionType, Writer
        except ImportError as exc:  # pragma: no cover - env without pip mcap
            raise RuntimeError(
                "COP MCAP recorder needs the Python mcap package "
                "(pip install mcap zstandard)"
            ) from exc

        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.case_id = safe_case_id(case_id)
        self.sil_profile = sil_profile or self.case_id
        self._fh = self.path.open("wb")
        self._writer = Writer(
            self._fh,
            chunk_size=786432,
            compression=CompressionType.ZSTD,
            enable_crcs=True,
            use_chunking=True,
        )
        self._writer.start(profile=PROFILE, library=LIBRARY)
        self._snap_schema = self._writer.register_schema(
            name="cuas.CopSnapshot",
            encoding="jsonschema",
            data=_SNAPSHOT_SCHEMA,
        )
        self._trk_schema = self._writer.register_schema(
            name="cuas.TrackTable",
            encoding="jsonschema",
            data=_TRACKS_SCHEMA,
        )
        self._snap_ch = self._writer.register_channel(
            topic=SNAPSHOT_TOPIC,
            message_encoding="json",
            schema_id=self._snap_schema,
            metadata={"source": "cop"},
        )
        self._trk_ch = self._writer.register_channel(
            topic=TRACKS_TOPIC,
            message_encoding="json",
            schema_id=self._trk_schema,
            metadata={"source": "ground_tracks"},
        )
        meta = {
            "case_id": self.case_id,
            "sil_profile": self.sil_profile,
            "legal_banner": LEGAL_BANNER,
            "sha256_placeholder": SHA256_PLACEHOLDER,
            "recorder": LIBRARY,
        }
        if extra_metadata:
            meta.update({str(k): str(v) for k, v in extra_metadata.items()})
        self._writer.add_metadata(CASE_METADATA, meta)
        self._seq_snap = 0
        self._seq_trk = 0
        self._closed = False
        self._n_snap = 0
        self._n_trk = 0

    @property
    def snapshot_count(self) -> int:
        return self._n_snap

    @property
    def track_count(self) -> int:
        return self._n_trk

    def write_snapshot(self, payload: Union[bytes, str, Mapping[str, Any]], t_ns: Optional[int] = None) -> None:
        self._check_open()
        data = _as_json_bytes(payload)
        ts = int(t_ns if t_ns is not None else now_ns())
        self._seq_snap += 1
        self._writer.add_message(
            channel_id=self._snap_ch,
            log_time=ts,
            publish_time=ts,
            data=data,
            sequence=self._seq_snap,
        )
        self._n_snap += 1

    def write_tracks(self, payload: Union[bytes, str, Mapping[str, Any]], t_ns: Optional[int] = None) -> None:
        self._check_open()
        data = _as_json_bytes(payload)
        ts = int(t_ns if t_ns is not None else now_ns())
        self._seq_trk += 1
        self._writer.add_message(
            channel_id=self._trk_ch,
            log_time=ts,
            publish_time=ts,
            data=data,
            sequence=self._seq_trk,
        )
        self._n_trk += 1

    def write_cop(self, snapshot: Mapping[str, Any], t_ns: Optional[int] = None) -> None:
        """Write snapshot and the embedded track table as two channels."""
        ts = int(t_ns if t_ns is not None else now_ns())
        self.write_snapshot(snapshot, ts)
        tracks = snapshot.get("tracks") or []
        self.write_tracks(
            track_table_payload(tracks, str(snapshot.get("radar_source") or ""), ts),
            ts,
        )

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self._writer.finish()
        finally:
            self._fh.close()

    def close_and_seal(self) -> SealResult:
        self.close()
        sidecar = write_seal(self.path)
        return SealResult(self.path, sidecar, read_seal(sidecar))

    def _check_open(self) -> None:
        if self._closed:
            raise RuntimeError("CopMcapWriter is closed")


def _as_json_bytes(payload: Union[bytes, str, Mapping[str, Any]]) -> bytes:
    if isinstance(payload, bytes):
        return payload
    if isinstance(payload, str):
        return payload.encode("utf-8")
    return json_dumps(payload)


def iter_json_messages(
    mcap_path: Union[str, Path],
    topic: Optional[str] = None,
) -> Iterable[tuple[str, dict[str, Any], int]]:
    from mcap.reader import make_reader

    with Path(mcap_path).open("rb") as fh:
        reader = make_reader(fh)
        for _schema, channel, message in reader.iter_messages(topics=topic):
            if channel.message_encoding != "json":
                continue
            body = json.loads(message.data.decode("utf-8"))
            yield channel.topic, body, int(message.log_time)


def read_case_metadata(mcap_path: Union[str, Path]) -> dict[str, str]:
    from mcap.reader import make_reader

    with Path(mcap_path).open("rb") as fh:
        reader = make_reader(fh)
        for meta in reader.iter_metadata():
            if meta.name == CASE_METADATA:
                return dict(meta.metadata)
    return {}


def require_sil_evidence(
    mcap_path: Union[str, Path],
    *,
    expect_classes: Iterable[str] = ("drone", "bird"),
    expect_track_id: int = 42,
    expect_canister: bool = False,
    min_snapshots: int = 1,
    min_track_tables: int = 1,
) -> dict[str, Any]:
    """Raise AssertionError unless the bag is a sealed COP SIL recording."""
    path = Path(mcap_path)
    if not path.is_file():
        raise AssertionError(f"MCAP missing: {path}")
    if path.stat().st_size < 32:
        raise AssertionError(f"MCAP empty: {path}")
    try:
        info = inspect_cop_bag(path)
    except Exception as exc:  # noqa: BLE001 — tests want the bag path, not a traceback
        raise AssertionError(f"MCAP unreadable (recorder may not have sealed): {path}: {exc}") from exc
    errors: list[str] = []
    if not info["sealed"]:
        errors.append(f"SHA-256 sidecar missing or mismatch ({info['sidecar']})")
    if info["n_snapshot"] < min_snapshots:
        errors.append(f"need >={min_snapshots} snapshots, got {info['n_snapshot']}")
    if info["n_tracks"] < min_track_tables:
        errors.append(f"need >={min_track_tables} track tables, got {info['n_tracks']}")
    missing = [c for c in expect_classes if c not in info["classes"]]
    if missing:
        errors.append(f"missing track classes {missing} in {info['classes']}")
    if expect_track_id not in info["track_ids"] and expect_track_id not in info["designated_ids"]:
        errors.append(f"track_id {expect_track_id} not in {info['track_ids']}")
    if LEGAL_BANNER not in info["legal_banners"] and not info["legal_banners"]:
        # Banner lives on snapshots; empty banners mean no snapshot JSON decoded.
        errors.append("legal_banner missing on COP snapshots")
    elif info["legal_banners"] and LEGAL_BANNER not in info["legal_banners"]:
        errors.append(f"unexpected legal_banner {info['legal_banners']}")
    meta = info["metadata"]
    if meta.get("sha256_placeholder") != SHA256_PLACEHOLDER:
        errors.append("in-file metadata must not hold the integrity hash")
    if expect_canister and not info["canister_phases"]:
        errors.append("expected canister phase on COP snapshot")
    if errors:
        raise AssertionError("; ".join(errors) + f"; inspect={info}")
    return info


def inspect_cop_bag(mcap_path: Union[str, Path]) -> dict[str, Any]:
    """Summarize a sealed (or unsealed) COP MCAP for tests and ops."""
    classes: set[str] = set()
    track_ids: set[int] = set()
    banners: set[str] = set()
    canister_phases: set[str] = set()
    n_snap = 0
    n_trk = 0
    designated_ids: set[int] = set()
    for topic, body, _t in iter_json_messages(mcap_path):
        if topic == SNAPSHOT_TOPIC:
            n_snap += 1
            if body.get("legal_banner"):
                banners.add(str(body["legal_banner"]))
            if "track_id" in body:
                designated_ids.add(int(body["track_id"]))
            can = body.get("canister") or {}
            if can.get("phase"):
                canister_phases.add(str(can["phase"]))
            for row in body.get("tracks") or []:
                classes.add(str(row.get("class") or ""))
                track_ids.add(int(row.get("track_id") or 0))
        elif topic == TRACKS_TOPIC:
            n_trk += 1
            for row in body.get("tracks") or []:
                classes.add(str(row.get("class") or ""))
                track_ids.add(int(row.get("track_id") or 0))
    sidecar = seal_path_for(mcap_path)
    return {
        "path": str(mcap_path),
        "sidecar": str(sidecar),
        "n_snapshot": n_snap,
        "n_tracks": n_trk,
        "classes": sorted(c for c in classes if c),
        "track_ids": sorted(track_ids),
        "designated_ids": sorted(designated_ids),
        "legal_banners": sorted(banners),
        "canister_phases": sorted(canister_phases),
        "metadata": read_case_metadata(mcap_path),
        "sealed": sidecar.is_file() and verify_seal(mcap_path, sidecar),
        "sha256": sha256_file(mcap_path) if Path(mcap_path).is_file() else "",
    }
