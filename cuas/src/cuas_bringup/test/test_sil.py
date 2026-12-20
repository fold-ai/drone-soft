"""ROS 2 SIL checks: designation gate, mid-course, seeker handover, dropout, abort."""

from __future__ import annotations

import os
import sys
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "launch"))
from mcu_payload import mcu_and_payload_nodes  # noqa: E402
from cuas_msgs.msg import KinematicState, MissionMode, OperatorCommand
from cuas_msgs.srv import DesignateTarget, RequestArmTakeoff


def _nodes(seeker_enabled: str = "true", dropout: str = "0.0", abort: str = "0.0",
           auto_des: str = "false", auto_arm: str = "false"):
    return [
        launch_ros.actions.Node(
            package="cuas_px4_adapter",
            executable="px4_sitl_mock",
            name="px4_sitl_mock",
            parameters=[{"start_d": -5.0}],
        ),
        launch_ros.actions.Node(
            package="cuas_px4_adapter",
            executable="px4_uxrce_adapter",
            name="px4_uxrce_adapter",
        ),
        launch_ros.actions.Node(
            package="cuas_onboard",
            executable="onboard_node",
            name="onboard_node",
            parameters=[{
                "t_coast_s": 0.4,
                "uplink_stale_s": 0.2,
                "r_seeker_m": 80.0,
                "r_seeker_lock_m": 80.0,
                "r_seeker_min_m": 1.0,
                "he_max_rad": 0.8,
                "min_seeker_quality": 0.5,
            }],
        ),
        *mcu_and_payload_nodes(),
        launch_ros.actions.Node(
            package="cuas_seeker",
            executable="mock_seeker_node",
            name="mock_seeker",
            parameters=[{"enabled": seeker_enabled == "true", "lock_range_m": 80.0}],
        ),
        launch_ros.actions.Node(
            package="cuas_ground",
            executable="ground_node",
            name="ground_node",
            parameters=[
                {
                    "auto_designate": auto_des == "true",
                    "auto_arm": auto_arm == "true",
                    "dropout_after_s": float(dropout),
                    "abort_after_s": float(abort),
                    "target_n": 50.0,
                    "target_d": -15.0,
                    "target_vn": -10.0,
                }
            ],
        ),
    ]


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription(
        _nodes() + [launch_testing.actions.ReadyToTest()]
    )


def _wait_mode(node, sub_msgs, predicate, timeout_s=6.0):
    end = time.time() + timeout_s
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        for m in reversed(sub_msgs):
            if predicate(m):
                return m
    return None


class TestSil(unittest.TestCase):
    def test_01_no_fly_without_designation(self):
        rclpy.init()
        node = rclpy.create_node("sil_tester_arm")
        cli = node.create_client(RequestArmTakeoff, "/cuas/onboard/request_arm_takeoff")
        self.assertTrue(cli.wait_for_service(timeout_sec=8.0))
        req = RequestArmTakeoff.Request()
        req.track_id = 42
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        self.assertTrue(fut.done())
        self.assertFalse(fut.result().accepted)
        node.destroy_node()
        rclpy.shutdown()

    def test_02_midcourse_handover_and_abort(self):
        rclpy.init()
        node = rclpy.create_node("sil_tester")
        modes = []
        node.create_subscription(MissionMode, "/cuas/onboard/mission_mode", modes.append, 20)
        des = node.create_client(DesignateTarget, "/cuas/ground/designate")
        arm = node.create_client(RequestArmTakeoff, "/cuas/onboard/request_arm_takeoff")
        op_pub = node.create_publisher(OperatorCommand, "/cuas/ground/operator_command", 10)
        self.assertTrue(des.wait_for_service(timeout_sec=8.0))
        self.assertTrue(arm.wait_for_service(timeout_sec=8.0))

        req = DesignateTarget.Request()
        req.track_id = 42
        req.frame = 0
        req.last_state = KinematicState()
        req.last_state.position = [50.0, 0.0, -15.0]
        req.last_state.velocity = [-10.0, 0.0, 0.0]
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

        mid = _wait_mode(node, modes, lambda m: m.mode == 2, timeout_s=5.0)
        self.assertIsNotNone(mid, "expected MIDCOURSE")

        term = _wait_mode(node, modes, lambda m: m.mode in (4, 5), timeout_s=8.0)
        self.assertIsNotNone(term, "expected TERMINAL/ENGAGE_WINDOW (seeker handover)")

        cmd = OperatorCommand()
        cmd.command = 3
        cmd.track_id = 42
        op_pub.publish(cmd)
        aborted = _wait_mode(node, modes, lambda m: m.mode in (6, 7), timeout_s=4.0)
        self.assertIsNotNone(aborted, "expected ABORT/RTB")

        node.destroy_node()
        rclpy.shutdown()
