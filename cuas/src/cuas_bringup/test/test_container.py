"""Container-launch SIL: stow → hatch → eject → uplink MIDCOURSE → UAS lock, not bird."""

from __future__ import annotations

import json
import os
import shutil
import sys
import time
import urllib.error
import urllib.request
import unittest
from pathlib import Path

import launch
import launch.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from cuas_msgs.msg import CanisterStatus, MissionMode, SeekerMeasurement, TrackUpdate
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

_BRINGUP = Path(__file__).resolve().parents[1]
if str(_BRINGUP) not in sys.path:
    sys.path.insert(0, str(_BRINGUP))

MCAP_DIR = "/tmp/cuas-container-mcap-test"
MCAP_CASE = "container"

_QOS_BE = QoSProfile(
    depth=20,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
)
_QOS_CAN = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
)

MIDCOURSE = 2
TERMINAL = 4
ENGAGE = 5
COAST_SEEKER = 8
REACQUIRE = 9
CLASS_UAS = 1
CLASS_BIRD = 2
PHASE_AIRBORNE = 5
HTTP_PORT = 8091


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(
        get_package_share_directory("cuas_bringup"), "launch", "container.launch.py"
    )
    shutil.rmtree(MCAP_DIR, ignore_errors=True)
    os.makedirs(MCAP_DIR, exist_ok=True)
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                PythonLaunchDescriptionSource(launch_file),
                launch_arguments={
                    "http_port": str(HTTP_PORT),
                    "mcap_dir": MCAP_DIR,
                    "mcap_case": MCAP_CASE,
                    "record_mcap": "true",
                }.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


def _spin_until(node, timeout_s, pred):
    end = time.time() + timeout_s
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if pred():
            return True
    return False


def _cop_get():
    url = f"http://127.0.0.1:{HTTP_PORT}/api/status"
    with urllib.request.urlopen(url, timeout=2.0) as resp:
        return json.loads(resp.read().decode())


def _cop_post(path, body=None):
    data = json.dumps(body or {}).encode()
    req = urllib.request.Request(
        f"http://127.0.0.1:{HTTP_PORT}{path}",
        data=data,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=2.0) as resp:
            return resp.status, json.loads(resp.read().decode())
    except urllib.error.HTTPError as exc:
        return exc.code, json.loads(exc.read().decode())


class TestContainerLaunch(unittest.TestCase):
    def test_stow_hatch_eject_uplink_lock_not_bird(self):
        rclpy.init()
        node = rclpy.create_node("container_sil_tester")
        modes = []
        tracks = []
        seeker = []
        cans = []
        airborne = {"ok": False}
        locked_in_tube = {"hit": False}

        def on_can(msg):
            cans.append(msg)
            if msg.airborne and msg.phase == PHASE_AIRBORNE:
                airborne["ok"] = True

        def on_seek(msg):
            seeker.append(msg)
            if msg.locked and not airborne["ok"]:
                locked_in_tube["hit"] = True

        node.create_subscription(MissionMode, "/cuas/onboard/mission_mode", modes.append, 50)
        node.create_subscription(TrackUpdate, "/cuas/radio/track_update", tracks.append, _QOS_BE)
        node.create_subscription(SeekerMeasurement, "/cuas/seeker/measurement", on_seek, _QOS_BE)
        node.create_subscription(CanisterStatus, "/cuas/canister/status", on_can, _QOS_CAN)

        self.assertTrue(
            _spin_until(node, 6.0, lambda: any(c.phase >= 1 for c in cans)),
            "expected canister INIT/READY while stowed",
        )
        self.assertFalse(
            locked_in_tube["hit"],
            "fail-closed: no seeker lock in tube (STOWED/INIT/READY/HATCH/EJECT)",
        )
        self.assertTrue(
            _spin_until(node, 8.0, lambda: any(c.phase == PHASE_AIRBORNE for c in cans)),
            "expected AIRBORNE after designate+dead-man+ARM hatch/eject",
        )
        self.assertTrue(
            _spin_until(node, 8.0, lambda: len(tracks) > 3),
            "expected packed-UDP TrackUpdate on /cuas/radio/track_update",
        )
        self.assertTrue(
            _spin_until(
                node,
                10.0,
                lambda: any(m.mode in (MIDCOURSE, TERMINAL, ENGAGE) for m in modes),
            ),
            "expected MIDCOURSE/TERMINAL/ENGAGE after canister airborne",
        )
        self.assertTrue(
            _spin_until(
                node,
                12.0,
                lambda: any(s.locked and s.classification == CLASS_UAS for s in seeker),
            ),
            "expected vision lock on 1–3 m UAS",
        )
        self.assertFalse(any(s.locked and s.classification == CLASS_BIRD for s in seeker))
        self.assertFalse(
            locked_in_tube["hit"],
            "fail-closed: no seeker lock until AIRBORNE (post-hatch)",
        )
        self.assertTrue(
            _spin_until(node, 8.0, lambda: any(m.mode in (COAST_SEEKER, REACQUIRE) for m in modes)),
            "expected COAST_SEEKER/REACQUIRE after FOV loss",
        )

        cop = _cop_get()
        self.assertEqual(cop.get("legal_banner"), "NET/INERT — no EMP/HPM")
        self.assertTrue(cop.get("designated"))
        self.assertEqual(cop.get("track_id"), 42)
        self.assertTrue(cop.get("arm_requested"))
        self.assertIn("canister", cop)
        self.assertTrue(cop["canister"].get("airborne") or cop["canister"].get("phase") == "AIRBORNE")
        classes = {t.get("class") for t in cop.get("tracks", [])}
        self.assertIn("drone", classes)
        self.assertIn("bird", classes)

        code, body = _cop_post("/api/designate", {"track_id": 7, "classification": "bird",
                                                 "engage_authorized": True})
        self.assertEqual(code, 400)
        code, body = _cop_post("/api/classify", {"track_id": 42, "classification": "bird"})
        self.assertEqual(code, 200)
        code, body = _cop_post("/api/fire", {})
        self.assertEqual(code, 400)
        self.assertFalse(body.get("accepted", True))

        node.destroy_node()
        rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestContainerMcapSeal(unittest.TestCase):
    def test_cop_tracks_hash_sealed(self, proc_info):
        from cuas_bringup.cop_mcap import mcap_paths, require_sil_evidence

        bag, sidecar = mcap_paths(MCAP_DIR, MCAP_CASE)
        info = require_sil_evidence(
            bag,
            expect_classes=("drone", "bird"),
            expect_track_id=42,
            expect_canister=True,
        )
        self.assertTrue(sidecar.is_file())
        self.assertGreaterEqual(info["n_snapshot"], 1)
        self.assertTrue(info["canister_phases"], info)
