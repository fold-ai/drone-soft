"""L1 SIL: Gazebo Harmonic + PX4 SITL camera mule (virtual by default).

X500 (`gz_x500_mono_cam`) is a **camera/FOV mule only**. It is not the 10 km
tailsitter airframe. Score FOV containment vs mid-course miss here; do not
treat a successful mule intercept as a 10 km energy/dash result.

Always starts the ROS 2 interceptor SIL with vision and the uXRCE-DDS adapter
so canister/e2e OffboardSetpoint is published to `/fmu/in/trajectory_setpoint`.

Virtual (CI / this VM): `px4_sitl_mock` is the uXRCE endpoint.
Real SITL: set `PX4_AUTOPILOT_DIR` and have `MicroXRCEAgent` on PATH
(Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic: `HEADLESS=1
PX4_SYS_AUTOSTART=4010 PX4_SIM_MODEL=gz_x500_mono_cam` + `MicroXRCEAgent udp4 -p 8888`).
Optional extra include still honors `PX4_GZ_LAUNCH`. Unit tests do not require Gazebo.
No EMP/HPM.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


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
            DeclareLaunchArgument("backend", default_value="uxrce"),
            DeclareLaunchArgument("http_port", default_value="8090"),
            LogInfo(msg="gz_l1: Holybro X500 is SIL mule only (visual-seeker-stack.md §1)"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(sil),
                launch_arguments={
                    "use_vision": "true",
                    "px4_backend": LaunchConfiguration("backend"),
                    "world": LaunchConfiguration("world"),
                    "interceptor_model": LaunchConfiguration("interceptor_model"),
                    "http_port": LaunchConfiguration("http_port"),
                }.items(),
            ),
        ]
    )
