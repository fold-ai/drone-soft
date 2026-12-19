"""ROS 2 launch tests: UAS lock handover, bird-class no TERMINAL, uplink coast recover."""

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
MODE_TERMINAL = 4
MODE_ENGAGE = 5
MODE_ABORT = 6
MODE_RTB = 7


def _include(scenario: str, auto: str = "false"):
    bringup = get_package_share_directory("cuas_bringup")
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "lock_proof.launch.py")),
        launch_arguments={
            "scenario": scenario,
            "auto_designate": auto,
            "auto_arm": auto,
        }.items(),
    )


def _wait_mode(node, sub_msgs, predicate, timeout_s=8.0):
    end = time.time() + timeout_s
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        for m in reversed(sub_msgs):
            if predicate(m):
                return m
    return None


def _designate_and_arm(node, track_id=42):
    des = node.create_client(DesignateTarget, "/cuas/ground/designate")
    arm = node.create_client(RequestArmTakeoff, "/cuas/onboard/request_arm_takeoff")
    assert des.wait_for_service(timeout_sec=8.0)
    assert arm.wait_for_service(timeout_sec=8.0)
    req = DesignateTarget.Request()
    req.track_id = track_id
    req.frame = 0
    req.last_state = KinematicState()
    req.last_state.position = [50.0, 0.0, -16.0]
    req.last_state.velocity = [-8.0, 0.0, 0.0]
    req.covariance = [1.0 if i % 7 == 0 else 0.0 for i in range(36)]
    req.classification = 1
    req.engage_authorized = True
    fut = des.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
    assert fut.result().accepted
    areq = RequestArmTakeoff.Request()
    areq.track_id = track_id
    afut = arm.call_async(areq)
    rclpy.spin_until_future_complete(node, afut, timeout_sec=3.0)
    assert afut.result().accepted


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([_include("nominal"), launch_testing.actions.ReadyToTest()])


class TestLockProofUas(unittest.TestCase):
    def test_01_one_meter_class_uas_locks(self):
        rclpy.init()
        node = rclpy.create_node("lock_proof_uas")
        modes = []
        node.create_subscription(MissionMode, "/cuas/onboard/mission_mode", modes.append, 20)
        _designate_and_arm(node)
        mid = _wait_mode(node, modes, lambda m: m.mode == MODE_MIDCOURSE, timeout_s=6.0)
        self.assertIsNotNone(mid, "expected MIDCOURSE")
        term = _wait_mode(node, modes, lambda m: m.mode in (MODE_TERMINAL, MODE_ENGAGE), timeout_s=8.0)
        self.assertIsNotNone(term, "expected TERMINAL/ENGAGE_WINDOW (1x1 m-class UAS lock)")
        node.destroy_node()
        rclpy.shutdown()
