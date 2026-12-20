"""gz_l1: virtual uXRCE-DDS (X500 mule). OffboardSetpoint must hit /fmu/in."""

from __future__ import annotations

import os
import time
import unittest

import launch
import launch.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from cuas_msgs.msg import OffboardSetpoint, OwnshipState
from launch.launch_description_sources import PythonLaunchDescriptionSource
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

_QOS = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)


@pytest.mark.launch_test
def generate_test_description():
    gz = os.path.join(get_package_share_directory("cuas_bringup"), "launch", "gz_l1.launch.py")
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gz),
                launch_arguments={"http_port": "0"}.items(),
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


class TestGzL1Uxrce(unittest.TestCase):
    def test_offboard_setpoint_reaches_fmu(self):
        rclpy.init()
        node = rclpy.create_node("gz_l1_uxrce_tester")
        own = []
        sp = []
        traj = []
        mode = []
        cmd = []
        node.create_subscription(OwnshipState, "/cuas/px4/ownship", own.append, _QOS)
        node.create_subscription(OffboardSetpoint, "/cuas/onboard/offboard_setpoint", sp.append, _QOS)
        node.create_subscription(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", traj.append, _QOS)
        node.create_subscription(OffboardControlMode, "/fmu/in/offboard_control_mode", mode.append, _QOS)
        node.create_subscription(VehicleCommand, "/fmu/in/vehicle_command", cmd.append, _QOS)

        self.assertTrue(
            _spin_until(node, 8.0, lambda: len(own) > 3),
            "expected OwnshipState from uXRCE adapter (virtual SITL mock)",
        )
        self.assertTrue(
            _spin_until(node, 12.0, lambda: len(sp) > 0),
            "expected canister/e2e-style OffboardSetpoint from onboard",
        )
        self.assertTrue(
            _spin_until(node, 8.0, lambda: len(traj) > 0),
            "OffboardSetpoint must be published on /fmu/in/trajectory_setpoint",
        )
        self.assertTrue(
            _spin_until(node, 8.0, lambda: len(mode) > 0),
            "expected OffboardControlMode heartbeat on /fmu/in",
        )
        armed_offboard = _spin_until(
            node,
            6.0,
            lambda: any(o.offboard_active for o in own)
            or any(
                c.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE and abs(c.param2 - 6.0) < 0.1
                for c in cmd
            ),
        )
        self.assertTrue(
            armed_offboard,
            "expected OwnshipState.offboard_active or VEHICLE_CMD_DO_SET_MODE param2=6",
        )
        node.destroy_node()
        rclpy.shutdown()
