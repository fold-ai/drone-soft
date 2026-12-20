"""Virtual uXRCE-DDS: OffboardSetpoint → /fmu/in, OwnshipState back."""

from __future__ import annotations

import math
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from cuas_msgs.msg import OffboardSetpoint, OwnshipState
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

_QOS = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription(
        [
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


class TestUxrceLoop(unittest.TestCase):
    def test_offboard_setpoint_to_fmu_and_ownship(self):
        rclpy.init()
        node = rclpy.create_node("uxrce_loop_tester")
        own, traj, mode, cmd = [], [], [], []
        node.create_subscription(OwnshipState, "/cuas/px4/ownship", own.append, _QOS)
        node.create_subscription(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", traj.append, _QOS)
        node.create_subscription(OffboardControlMode, "/fmu/in/offboard_control_mode", mode.append, _QOS)
        node.create_subscription(VehicleCommand, "/fmu/in/vehicle_command", cmd.append, _QOS)
        pub = node.create_publisher(OffboardSetpoint, "/cuas/onboard/offboard_setpoint", _QOS)

        self.assertTrue(
            _spin_until(node, 5.0, lambda: len(own) > 2),
            "mock VehicleLocalPosition must become OwnshipState",
        )
        self.assertAlmostEqual(own[-1].state.position[2], -5.0, delta=0.5)

        sp = OffboardSetpoint()
        sp.frame = 0
        sp.position_valid = True
        sp.velocity_valid = True
        sp.acceleration_valid = True
        sp.position = [4.0, 0.0, -5.0]
        sp.velocity = [2.0, 0.0, 0.0]
        sp.acceleration = [0.5, 0.0, 0.0]
        sp.yaw = 0.0

        def midcourse():
            sp.header.stamp = node.get_clock().now().to_msg()
            pub.publish(sp)
            return (
                any(math.isfinite(t.position[0]) and abs(t.position[0] - 4.0) < 0.1 for t in traj)
                and any(m.position for m in mode)
                and any(o.offboard_active for o in own)
            )

        self.assertTrue(
            _spin_until(node, 6.0, midcourse),
            "OffboardSetpoint must become /fmu/in/trajectory_setpoint with Offboard heartbeat",
        )
        self.assertTrue(
            any(
                c.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE and abs(c.param2 - 6.0) < 0.1
                for c in cmd
            )
            or any(o.offboard_active for o in own)
        )

        traj.clear()
        term = OffboardSetpoint()
        term.frame = 0
        term.position_valid = False
        term.velocity_valid = False
        term.acceleration_valid = True
        nan = float("nan")
        term.position = [nan, nan, nan]
        term.velocity = [nan, nan, nan]
        term.acceleration = [3.0, 0.0, 0.0]
        term.yaw = 0.1

        def terminal():
            term.header.stamp = node.get_clock().now().to_msg()
            pub.publish(term)
            return any(
                math.isnan(t.position[0])
                and math.isnan(t.velocity[0])
                and abs(t.acceleration[0] - 3.0) < 0.1
                for t in traj
            )

        self.assertTrue(
            _spin_until(node, 3.0, terminal),
            "terminal setpoint must NaN p/v on /fmu/in/trajectory_setpoint",
        )
        node.destroy_node()
        rclpy.shutdown()
