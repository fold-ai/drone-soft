"""Packed UDP SIL: 10 km delay stays MIDCOURSE; burst loss proves COAST_UPLINK."""

from __future__ import annotations

import os
import socket
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from cuas_msgs.msg import KinematicState, MissionMode, TrackUpdate
from cuas_msgs.srv import DesignateTarget, RequestArmTakeoff
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

_QOS_BE = QoSProfile(
    depth=20,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
)

MODE_MIDCOURSE = 2
MODE_COAST_UPLINK = 3
MODE_ABORT = 6
MODE_RTB = 7

CONTROL_PORT = 45319


def _send_burst(duration_s: float) -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.sendto(f"BURST {duration_s}".encode("ascii"), ("127.0.0.1", CONTROL_PORT))
    finally:
        sock.close()


@pytest.mark.launch_test
def generate_test_description():
    bringup = get_package_share_directory("cuas_bringup")
    return launch.LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "radio_sil.launch.py")),
                launch_arguments={
                    "delay_ms": "30.0",
                    "jitter_ms": "8.0",
                    "loss": "0.0",
                    "reorder": "0.02",
                    "auto_designate": "false",
                    "auto_arm": "false",
                    "control_port": str(CONTROL_PORT),
                }.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestRadioSilCoast(unittest.TestCase):
    def test_delay_then_burst_coast_uplink(self):
        rclpy.init()
        node = rclpy.create_node("radio_sil_coast")
        modes = []
        tracks = []
        node.create_subscription(MissionMode, "/cuas/onboard/mission_mode", modes.append, 20)
        node.create_subscription(
            TrackUpdate,
            "/cuas/radio/track_update",
            tracks.append,
            _QOS_BE,
        )
        des = node.create_client(DesignateTarget, "/cuas/ground/designate")
        arm = node.create_client(RequestArmTakeoff, "/cuas/onboard/request_arm_takeoff")
        self.assertTrue(des.wait_for_service(timeout_sec=8.0))
        self.assertTrue(arm.wait_for_service(timeout_sec=8.0))

        req = DesignateTarget.Request()
        req.track_id = 42
        req.frame = 0
        req.last_state = KinematicState()
        req.last_state.position = [80.0, 0.0, -16.0]
        req.last_state.velocity = [-8.0, 0.0, 0.0]
        req.covariance = [1.0 if i % 7 == 0 else 0.0 for i in range(36)]
        req.classification = 1
        req.engage_authorized = True
        fut = des.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        self.assertTrue(fut.result().accepted)

        areq = RequestArmTakeoff.Request()
        areq.track_id = 42
        afut = arm.call_async(areq)
        rclpy.spin_until_future_complete(node, afut, timeout_sec=3.0)
        self.assertTrue(afut.result().accepted)

        def wait_from(pred, start, timeout_s):
            end = time.time() + timeout_s
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
                for m in modes[start:]:
                    if pred(m):
                        return m
            return None

        mid = wait_from(lambda m: m.mode == MODE_MIDCOURSE, 0, 8.0)
        self.assertIsNotNone(mid, "expected MIDCOURSE on delayed packed UDP")

        # 10 km envelope: delay is on the RF hop, not a coast.
        lat_ms = []
        end = time.time() + 1.2
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            for t in tracks:
                if t.uplink_latency_ns > 0:
                    lat_ms.append(t.uplink_latency_ns / 1e6)
        self.assertGreater(len(lat_ms), 3, "expected packed TrackUpdate with t_sent/t_receive")
        median = sorted(lat_ms)[len(lat_ms) // 2]
        self.assertGreater(median, 15.0, f"10 km SIL delay too small: {median:.1f} ms")
        self.assertLess(median, 120.0, f"10 km SIL delay too large: {median:.1f} ms")
        for m in modes:
            self.assertNotEqual(m.mode, MODE_COAST_UPLINK, "delay/jitter must not coast")
            self.assertNotIn(m.mode, (MODE_ABORT, MODE_RTB), m.reason)

        after_mid = len(modes)
        _send_burst(0.70)  # > uplink_stale_s 0.25, < t_coast_s 2.0
        coast = wait_from(lambda m: m.mode == MODE_COAST_UPLINK, after_mid, 10.0)
        self.assertIsNotNone(coast, "expected COAST_UPLINK from packed-UDP blackout")

        after_coast = len(modes)
        recovered = wait_from(lambda m: m.mode == MODE_MIDCOURSE, after_coast, 6.0)
        self.assertIsNotNone(recovered, "expected MIDCOURSE after uplink restore")
        for m in modes:
            self.assertNotIn(m.mode, (MODE_ABORT, MODE_RTB), m.reason)

        node.destroy_node()
        rclpy.shutdown()
