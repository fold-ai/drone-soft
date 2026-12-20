"""SIL launch that proves intercept lock (visual-seeker-stack.md §2.4–2.6).

Scenarios (arg `scenario`):
  nominal       — 1×1 m-class UAS, mock seeker, lock handover
  uas_1m        — vision L0, wingspan 1.0 m
  uas_3m        — vision L0, wingspan 2.5 m (2–3 m class)
  bird          — bird *class* on mock seeker (no TERMINAL / no fire)
  bird_size     — vision L0, 0.25 m span (bird-sized, production px gate)
  turn_hold     — target coordinated turn; lock must hold ≥ 2 s
  fov_reacquire — strapdown (not slaved); crossing exit, yaw to predicted LOS
  uplink_coast  — ground mute then restore (COAST_UPLINK → MIDCOURSE)
                  Packed-UDP delay/jitter/loss + BURST: radio_sil.launch.py

X500 / mock kinematics are the SIL mule, not the 10 km tailsitter.
"""

from __future__ import annotations

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
from mcu_payload import mcu_and_payload_nodes  # noqa: E402

_SCENARIOS = {
    "nominal": {
        "seeker_enabled": True,
        "use_vision": False,
        "classification": 1,
        "gimbal_slaved": True,
        "wingspan_m": 1.0,
        "dropout_after_s": 0.0,
        "dropout_restore_after_s": 0.0,
        "target_yaw_rate_rps": 0.0,
        "target_n": 50.0,
        "target_e": 0.0,
        "target_vn": -8.0,
        "target_ve": 0.0,
    },
    "uas_1m": {
        "use_vision": True,
        "seeker_enabled": False,
        "wingspan_m": 1.0,
        "target_n": 45.0,
        "target_vn": -6.0,
    },
    "uas_3m": {
        "use_vision": True,
        "seeker_enabled": False,
        "wingspan_m": 2.5,
        "target_n": 70.0,
    },
    "bird": {
        "classification": 2,
        "wingspan_m": 0.25,
    },
    "bird_size": {
        "use_vision": True,
        "seeker_enabled": False,
        "wingspan_m": 0.25,
        "target_n": 60.0,
        "target_vn": -6.0,
    },
    "turn_hold": {
        "target_yaw_rate_rps": 0.4,
        "target_n": 45.0,
        "target_e": 2.0,
        "target_vn": -6.0,
        "target_ve": 4.0,
    },
    "fov_reacquire": {
        "gimbal_slaved": False,
        "target_n": 40.0,
        "target_e": 2.0,
        "target_vn": -4.0,
        "target_ve": 10.0,
    },
    "uplink_coast": {
        "seeker_enabled": False,
        "dropout_after_s": 6.0,
        "dropout_restore_after_s": 6.8,
        "target_n": 80.0,
    },
}


def _build(context, *args, **kwargs):
    name = LaunchConfiguration("scenario").perform(context)
    sc = dict(_SCENARIOS["nominal"])
    sc.update(_SCENARIOS.get(name, {}))
    use_vision = bool(sc["use_vision"])
    seeker_on = bool(sc["seeker_enabled"]) and not use_vision

    onboard_params = {
        "t_coast_s": 2.0,
        "uplink_stale_s": 0.25,
        "r_seeker_m": 80.0,
        "r_seeker_lock_m": 80.0,
        "r_seeker_min_m": 1.0,
        "he_max_rad": 0.8,
        "geofence_radius_m": 1500.0,
        "min_seeker_quality": 0.5,
    }
    nodes = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory("cuas_bringup"), "launch",
                             "px4_uxrce.launch.py")
            ),
            launch_arguments={"backend": "uxrce", "start_d": "-5.0"}.items(),
        ),
        Node(package="cuas_onboard", executable="onboard_node", name="onboard_node",
             output="screen", parameters=[onboard_params]),
        *mcu_and_payload_nodes(),
    ]
    if seeker_on:
        nodes.append(
            Node(
                package="cuas_seeker",
                executable="mock_seeker_node",
                name="mock_seeker",
                output="screen",
                parameters=[{
                    "enabled": True,
                    "lock_range_m": 80.0,
                    "gimbal_slaved": bool(sc["gimbal_slaved"]),
                    "classification": int(sc["classification"]),
                }],
            )
        )
    if use_vision:
        nodes.extend([
            Node(
                package="cuas_seeker",
                executable="synthetic_camera_node",
                name="synthetic_camera",
                output="screen",
                parameters=[{
                    "wingspan_m": float(sc["wingspan_m"]),
                    "fov_az_rad": 1.745,
                    "fov_el_rad": 1.22,
                }],
            ),
            Node(
                package="cuas_seeker",
                executable="vision_node",
                name="cuas_seeker",
                output="screen",
                parameters=[{"backend": "opencv_blob", "fov_az_rad": 1.745, "fov_el_rad": 1.22}],
            ),
        ])
    nodes.append(
        Node(
            package="cuas_ground",
            executable="ground_node",
            name="ground_node",
            output="screen",
            parameters=[{
                "auto_designate": LaunchConfiguration("auto_designate"),
                "auto_arm": LaunchConfiguration("auto_arm"),
                "dropout_after_s": float(sc["dropout_after_s"]),
                "dropout_restore_after_s": float(sc["dropout_restore_after_s"]),
                "target_yaw_rate_rps": float(sc["target_yaw_rate_rps"]),
                "classification": int(sc["classification"]),
                "track_id": 42,
                "target_n": float(sc["target_n"]),
                "target_e": float(sc["target_e"]),
                "target_d": -16.0,
                "target_vn": float(sc["target_vn"]),
                "target_ve": float(sc["target_ve"]),
            }],
        )
    )
    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scenario",
                default_value="nominal",
                description="nominal|uas_1m|uas_3m|bird|bird_size|turn_hold|fov_reacquire|uplink_coast",
            ),
            DeclareLaunchArgument("auto_designate", default_value="true"),
            DeclareLaunchArgument("auto_arm", default_value="true"),
            OpaqueFunction(function=_build),
        ]
    )
