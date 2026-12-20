"""E2E SIL: designate → uplink → midcourse → 1–3 m drone lock (not bird) → FOV recapture."""

from __future__ import annotations

import json
import os
import shutil
import sys
import time
import unittest
import urllib.request
from pathlib import Path

import launch
import launch.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from cuas_msgs.msg import MissionMode, SeekerMeasurement, TrackUpdate
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

_BRINGUP = Path(__file__).resolve().parents[1]
if str(_BRINGUP) not in sys.path:
    sys.path.insert(0, str(_BRINGUP))

MCAP_DIR = "/tmp/cuas-e2e-mcap-test"
MCAP_CASE = "e2e"
HTTP_PORT = 8092

# Match C++ nodes: TrackUpdate / SeekerMeasurement are BEST_EFFORT.
_QOS_BE = QoSProfile(
    depth=20,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
)

MIDCOURSE = 2
TERMINAL = 4
ENGAGE = 5
COAST_SEEKER = 8
REACQUIRE = 9
CLASS_UAS = 1
CLASS_BIRD = 2


@pytest.mark.launch_test
def generate_test_description():
    e2e = os.path.join(get_package_share_directory("cuas_bringup"), "launch", "e2e.launch.py")
    shutil.rmtree(MCAP_DIR, ignore_errors=True)
    os.makedirs(MCAP_DIR, exist_ok=True)
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                PythonLaunchDescriptionSource(e2e),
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


class TestE2eSil(unittest.TestCase):
    def test_ground_air_lock_not_bird_fov_recapture(self):
        rclpy.init()
        node = rclpy.create_node("e2e_sil_tester")
        modes = []
        tracks = []
        seeker = []
        node.create_subscription(MissionMode, "/cuas/onboard/mission_mode", modes.append, 50)
        node.create_subscription(TrackUpdate, "/cuas/radio/track_update", tracks.append, _QOS_BE)
        node.create_subscription(SeekerMeasurement, "/cuas/seeker/measurement", seeker.append, _QOS_BE)

        self.assertTrue(
            _spin_until(node, 8.0, lambda: len(tracks) > 3),
            "expected packed-UDP uplink TrackUpdate on /cuas/radio/track_update",
        )
        # Close-in e2e (target_n=28, r_engage_m=25) can leave MIDCOURSE for
        # ENGAGE_WINDOW before this subscriber matches. Any of these means the
        # packed-UDP uplink armed the vehicle.
        self.assertTrue(
            _spin_until(
                node,
                8.0,
                lambda: any(m.mode in (MIDCOURSE, TERMINAL, ENGAGE) for m in modes),
            ),
            "expected MIDCOURSE/TERMINAL/ENGAGE on fused uplink",
        )
        self.assertTrue(
            _spin_until(
                node,
                12.0,
                lambda: any(
                    s.locked and s.classification == CLASS_UAS for s in seeker
                ),
            ),
            "expected vision lock on 1–3 m UAS",
        )
        self.assertFalse(any(s.locked and s.classification == CLASS_BIRD for s in seeker))
        self.assertTrue(
            _spin_until(node, 8.0, lambda: any(m.mode in (TERMINAL, ENGAGE) for m in modes)),
            "expected TERMINAL after dual-AND handover",
        )
        self.assertTrue(
            _spin_until(
                node,
                6.0,
                lambda: any(m.mode in (COAST_SEEKER, REACQUIRE) for m in modes),
            ),
            "expected COAST_SEEKER/REACQUIRE after FOV loss",
        )
        term_after_loss = False

        def recaptured():
            nonlocal term_after_loss
            saw_loss = False
            for m in modes:
                if m.mode in (COAST_SEEKER, REACQUIRE):
                    saw_loss = True
                elif saw_loss and m.mode in (TERMINAL, ENGAGE):
                    term_after_loss = True
                    return True
            return False

        self.assertTrue(
            _spin_until(node, 8.0, recaptured) and term_after_loss,
            "expected TERMINAL recapture after FOV restore",
        )
        self.assertFalse(any(s.locked and s.classification == CLASS_BIRD for s in seeker))

        # Hold the COP HTTP server up so record_cop_mcap can seal snapshots
        # (http_port 0 never writes track tables on a sub-second e2e).
        def _cop_ready():
            try:
                with urllib.request.urlopen(
                    f"http://127.0.0.1:{HTTP_PORT}/api/status", timeout=0.5
                ) as resp:
                    cop = json.loads(resp.read().decode())
            except (OSError, ValueError):
                return False
            classes = {t.get("class") for t in cop.get("tracks", [])}
            return cop.get("track_id") == 42 and "drone" in classes and "bird" in classes

        self.assertTrue(_spin_until(node, 4.0, _cop_ready), "expected COP HTTP snapshot for MCAP")
        time.sleep(0.35)

        node.destroy_node()
        rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestE2eMcapSeal(unittest.TestCase):
    def test_cop_tracks_hash_sealed(self, proc_info):
        from cuas_bringup.cop_mcap import mcap_paths, require_sil_evidence

        bag, sidecar = mcap_paths(MCAP_DIR, MCAP_CASE)
        info = require_sil_evidence(bag, expect_classes=("drone", "bird"), expect_track_id=42)
        self.assertTrue(sidecar.is_file())
        self.assertGreaterEqual(info["n_snapshot"], 1)
        self.assertGreaterEqual(info["n_tracks"], 1)
