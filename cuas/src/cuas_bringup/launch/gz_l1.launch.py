"""L1 SIL: Gazebo Harmonic + PX4 SITL camera mule.

X500 (`gz_x500_mono_cam`) is a **camera/FOV mule only**. It is not the 10 km
tailsitter airframe. Score FOV containment vs mid-course miss here; do not
treat a successful mule intercept as a 10 km energy/dash result.

This launch always starts the ROS 2 interceptor SIL with vision. If PX4's
Gazebo launch is on `PX4_GZ_LAUNCH` (or `px4_ros_com` is installed), it is
included. Unit tests do not require Gazebo.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _maybe_px4_gz(context, *args, **kwargs):
    path = os.environ.get("PX4_GZ_LAUNCH", "")
    if not path or not os.path.isfile(path):
        return [
            LogInfo(
                msg=(
                    "gz_l1: interceptor SIL only. Set PX4_GZ_LAUNCH to PX4 "
                    "gz_x500_mono_cam launch for the camera mule + a second X500 target."
                )
            )
        ]
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            launch_arguments={
                "world": LaunchConfiguration("world"),
            }.items(),
        )
    ]


def generate_launch_description() -> LaunchDescription:
    bringup = get_package_share_directory("cuas_bringup")
    sil = os.path.join(bringup, "launch", "sil.launch.py")
    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="default"),
            DeclareLaunchArgument(
                "interceptor_model",
                default_value="gz_x500_mono_cam",
                description="SIL mule only — not the 10 km tailsitter",
            ),
            DeclareLaunchArgument("target_model", default_value="gz_x500"),
            LogInfo(msg="gz_l1: Holybro X500 is SIL mule only (visual-seeker-stack.md §1)"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(sil),
                launch_arguments={"use_vision": "true"}.items(),
            ),
            OpaqueFunction(function=_maybe_px4_gz),
        ]
    )
