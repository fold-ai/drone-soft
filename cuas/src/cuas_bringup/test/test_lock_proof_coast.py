"""ROS 2 launch test: uplink dropout coasts then recovers (no abort)."""

from __future__ import annotations

import os
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from cuas_msgs.msg import KinematicState, MissionMode
from cuas_msgs.srv import DesignateTarget, RequestArmTakeoff
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

MODE_MIDCOURSE = 2
MODE_COAST_UPLINK = 3
MODE_ABORT = 6
MODE_RTB = 7


@pytest.mark.launch_test
def generate_test_description():
    bringup = get_package_share_directory("cuas_bringup")
    return launch.LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "lock_proof.launch.py")),
                launch_arguments={
                    "scenario": "uplink_coast",
                    "auto_designate": "false",
                    "auto_arm": "false",
                }.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestLockProofCoast(unittest.TestCase):
    def test_dropout_coast_then_recover(self):
        rclpy.init()
        node = rclpy.create_node("lock_proof_coast")
        modes = []
        node.create_subscription(MissionMode, "/cuas/onboard/mission_mode", modes.append, 20)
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

        def wait(pred, timeout_s):
            end = time.time() + timeout_s
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
                for m in reversed(modes):
                    if pred(m):
                        return m
            return None

        mid = wait(lambda m: m.mode == MODE_MIDCOURSE, 6.0)
        self.assertIsNotNone(mid, "expected MIDCOURSE before dropout")
        coast = wait(lambda m: m.mode == MODE_COAST_UPLINK, 10.0)
        self.assertIsNotNone(coast, "expected COAST_UPLINK during dropout")
        recovered = wait(lambda m: m.mode == MODE_MIDCOURSE, 6.0)
        self.assertIsNotNone(recovered, "expected MIDCOURSE after uplink restore")
        for m in modes:
            self.assertNotIn(m.mode, (MODE_ABORT, MODE_RTB), m.reason)
        node.destroy_node()
        rclpy.shutdown()
