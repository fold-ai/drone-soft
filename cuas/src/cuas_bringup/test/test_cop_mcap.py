"""COP MCAP writer + external SHA-256 seal (no ROS)."""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

try:
    import mcap as _mcap  # noqa: F401
except ImportError:  # pragma: no cover
    _mcap = None

from cuas_bringup.cop_mcap import (  # noqa: E402
    CASE_METADATA,
    LEGAL_BANNER,
    SHA256_PLACEHOLDER,
    CopMcapWriter,
    inspect_cop_bag,
    require_sil_evidence,
    seal_path_for,
    sha256_file,
    snapshot_from_status,
    track_table_payload,
    verify_seal,
    write_seal,
)

DRONE = {
    "track_id": 42,
    "class": "drone",
    "radar_class": "drone",
    "snr_db": 18.0,
    "designated": True,
    "n": 40.0,
    "e": 0.3,
    "d": -7.0,
    "vn": -3.0,
    "ve": 0.0,
    "vd": 0.0,
    "quality": "confirmed",
    "age_s": 0.05,
    "engage_ok": True,
    "source": "synthetic",
}
BIRD = {
    "track_id": 7,
    "class": "bird",
    "radar_class": "bird",
    "snr_db": 9.0,
    "designated": False,
    "n": 22.0,
    "e": 12.0,
    "d": -6.0,
    "vn": 0.0,
    "ve": 1.0,
    "vd": 0.0,
    "quality": "confirmed",
    "age_s": 0.05,
    "engage_ok": False,
    "source": "synthetic",
}
PERSON = {
    "track_id": 99,
    "class": "person",
    "radar_class": "person",
    "snr_db": 6.0,
    "designated": False,
    "n": 8.0,
    "e": -4.0,
    "d": 0.0,
    "vn": 0.0,
    "ve": 0.0,
    "vd": 0.0,
    "quality": "confirmed",
    "age_s": 0.1,
    "engage_ok": False,
    "source": "synthetic",
}


def _cop_json() -> dict:
    return snapshot_from_status(
        {
            "designated": True,
            "designated_track_id": 42,
            "engage_authorized": True,
            "deadman_ok": True,
            "arm_requested": True,
            "operator_class": 1,
            "radar_source": "synthetic",
            "air_mode": 2,
            "air_mode_name": "MIDCOURSE",
            "lock_quality": 0.9,
            "seeker_locked": True,
            "legal_banner": LEGAL_BANNER,
        },
        [DRONE, BIRD, PERSON],
        canister={
            "phase": 5,
            "phase_name": "AIRBORNE",
            "gps_ok": True,
            "att_ok": True,
            "hatch_open": True,
            "airborne": True,
            "reason": "airborne; PX4 offboard",
        },
        stamp_ns=1_700_000_000_000_000_000,
    )


@unittest.skipIf(_mcap is None, "pip install mcap zstandard")
class TestCopMcapSeal(unittest.TestCase):
    def test_write_seal_roundtrip_tracks_and_snapshot(self) -> None:
        snap = _cop_json()
        with tempfile.TemporaryDirectory() as td:
            bag = Path(td) / "container-sil.mcap"
            w = CopMcapWriter(bag, case_id="container-sil", sil_profile="container")
            w.write_cop(snap, t_ns=1_700_000_000_000_000_000)
            w.write_cop(snap, t_ns=1_700_000_000_100_000_000)
            result = w.close_and_seal()

            self.assertTrue(result.mcap_path.is_file())
            self.assertTrue(result.sidecar_path.is_file())
            self.assertNotEqual(result.sidecar_path, result.mcap_path)
            self.assertTrue(result.ok())
            self.assertEqual(result.sha256, sha256_file(bag))
            self.assertEqual(len(result.sha256), 64)
            self.assertIn(bag.name, result.sidecar_path.read_text(encoding="utf-8"))

            # Integrity hash is outside the file (NIST IR 8387). Placeholder only in-band.
            raw = bag.read_bytes()
            self.assertNotIn(result.sha256.encode(), raw)
            self.assertIn(SHA256_PLACEHOLDER.encode(), raw)
            self.assertIn(CASE_METADATA.encode(), raw)
            self.assertIn(LEGAL_BANNER.encode(), raw)
            self.assertNotIn(b"EMP coil", raw)
            self.assertNotIn(b"HPM waveform", raw)

            info = require_sil_evidence(bag, expect_canister=True)
            self.assertGreaterEqual(info["n_snapshot"], 2)
            self.assertGreaterEqual(info["n_tracks"], 2)
            self.assertEqual(info["metadata"]["case_id"], "container-sil")
            self.assertEqual(info["metadata"]["sha256_placeholder"], SHA256_PLACEHOLDER)
            self.assertIn("drone", info["classes"])
            self.assertIn("bird", info["classes"])
            self.assertIn("person", info["classes"])
            self.assertIn(42, info["track_ids"])
            self.assertIn("AIRBORNE", info["canister_phases"])
            self.assertIn(LEGAL_BANNER, info["legal_banners"])

    def test_tamper_breaks_seal(self) -> None:
        snap = _cop_json()
        with tempfile.TemporaryDirectory() as td:
            bag = Path(td) / "e2e-sil.mcap"
            w = CopMcapWriter(bag, case_id="e2e-sil")
            w.write_cop(snap)
            w.close_and_seal()
            self.assertTrue(verify_seal(bag))
            blob = bytearray(bag.read_bytes())
            blob[-8] ^= 0xFF
            bag.write_bytes(bytes(blob))
            self.assertFalse(verify_seal(bag))
            with self.assertRaises(AssertionError):
                require_sil_evidence(bag)

    def test_http_snapshot_bytes_kept(self) -> None:
        body = json.dumps(
            {
                "designated": True,
                "track_id": 42,
                "legal_banner": LEGAL_BANNER,
                "tracks": [DRONE, BIRD],
                "air_mode": "TERMINAL",
            },
            separators=(",", ":"),
        ).encode()
        with tempfile.TemporaryDirectory() as td:
            bag = Path(td) / "http.mcap"
            w = CopMcapWriter(bag, case_id="http")
            w.write_snapshot(body, t_ns=10)
            w.write_tracks(track_table_payload([DRONE, BIRD], "synthetic", 10), 10)
            w.close_and_seal()
            info = inspect_cop_bag(bag)
            self.assertEqual(info["n_snapshot"], 1)
            self.assertIn("drone", info["classes"])
            self.assertIn("bird", info["classes"])

    def test_ros_style_track_mapping(self) -> None:
        table = track_table_payload(
            [
                {
                    "track_id": 42,
                    "operator_class": 1,
                    "classification": 1,
                    "designated": True,
                    "position": [28.0, 0.3, -7.0],
                    "velocity": [-3.0, 0.0, 0.0],
                    "quality": 0,
                    "snr_db": 12.0,
                },
                {
                    "track_id": 7,
                    "operator_class": 2,
                    "classification": 2,
                    "designated": False,
                    "position": [22.0, 12.0, -6.0],
                    "velocity": [0.0, 0.0, 0.0],
                    "quality": 0,
                },
            ],
            radar_source="synthetic",
            stamp_ns=5,
        )
        self.assertEqual(table["tracks"][0]["class"], "drone")
        self.assertEqual(table["tracks"][1]["class"], "bird")
        self.assertEqual(table["tracks"][0]["n"], 28.0)

    def test_seal_path_is_sidecar(self) -> None:
        p = Path("/tmp/foo.mcap")
        self.assertEqual(seal_path_for(p), Path("/tmp/foo.mcap.sha256"))
        self.assertNotEqual(seal_path_for(p), p)

    def test_write_seal_rejects_missing(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            missing = Path(td) / "nope.mcap"
            with self.assertRaises(FileNotFoundError):
                write_seal(missing)

    def test_require_sil_evidence_missing_bag(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            with self.assertRaises(AssertionError):
                require_sil_evidence(Path(td) / "missing.mcap")


if __name__ == "__main__":
    unittest.main()
