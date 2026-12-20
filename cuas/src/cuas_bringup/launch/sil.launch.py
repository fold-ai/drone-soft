"""Software-in-the-loop: ground + onboard + seeker + PX4 uXRCE + payload stub.

RF hop is packed UDP (cuas_radio). ROS 2 / Cyclone stays on the companion LAN.
Default seeker is the GNC mock; use_vision:=true swaps in /camera/image_raw + blob/YOLOX.
use_radio_bridge:=true is still a zero-impairment loopback. 10 km delay/jitter/loss:
`ros2 launch cuas_bringup radio_sil.launch.py` (not live Silvus).
ingest_mode:=sil_radar loops noisy CAT 048/062 (or JSON) through UDP :45210.

PX4: OffboardSetpoint → uXRCE-DDS `/fmu/in/*` (virtual mock, or real SITL).
`px4_backend:=sink` keeps the old point-mass node. `px4_backend:=none` if
another launch already started the adapter (gz_l1).

Full ground→air chain (1–3 m drone lock, bird reject, FOV recapture):
`ros2 launch cuas_bringup e2e.launch.py`
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.dirname(__file__))
from mcu_payload import mcu_and_payload_nodes  # noqa: E402


def generate_launch_description() -> LaunchDescription:
    seeker_enabled = LaunchConfiguration("seeker_enabled")
    dropout_after_s = LaunchConfiguration("dropout_after_s")
    abort_after_s = LaunchConfiguration("abort_after_s")
    auto_designate = LaunchConfiguration("auto_designate")
    auto_arm = LaunchConfiguration("auto_arm")
    use_vision = LaunchConfiguration("use_vision")
    use_radio_bridge = LaunchConfiguration("use_radio_bridge")
    ingest_mode = LaunchConfiguration("ingest_mode")
    inject_bird = LaunchConfiguration("inject_bird")
    uas_sigma_m = LaunchConfiguration("uas_sigma_m")
    use_operator_panel = LaunchConfiguration("use_operator_panel")

    return LaunchDescription(
        [
            DeclareLaunchArgument("scenario", default_value="nominal"),
            DeclareLaunchArgument("seeker_enabled", default_value="true"),
            DeclareLaunchArgument("dropout_after_s", default_value="0.0"),
            DeclareLaunchArgument("abort_after_s", default_value="0.0"),
            DeclareLaunchArgument("auto_designate", default_value="true"),
            DeclareLaunchArgument("auto_arm", default_value="true"),
            DeclareLaunchArgument("use_vision", default_value="false"),
            DeclareLaunchArgument("use_radio_bridge", default_value="false"),
            DeclareLaunchArgument("ingest_mode", default_value="synthetic"),
            DeclareLaunchArgument("inject_bird", default_value="false"),
            DeclareLaunchArgument("uas_sigma_m", default_value="2.0"),
            DeclareLaunchArgument("sil_asterix_cat", default_value="62"),
            DeclareLaunchArgument("use_operator_panel", default_value="false"),
            DeclareLaunchArgument("operator_port", default_value="8088"),
            DeclareLaunchArgument(
                "px4_backend",
                default_value="uxrce",
                description="uxrce (default) | sink | none",
            ),
            DeclareLaunchArgument("world", default_value="default"),
            DeclareLaunchArgument("interceptor_model", default_value="gz_x500_mono_cam"),
            DeclareLaunchArgument("http_port", default_value="8090"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory("cuas_bringup"), "launch",
                                 "px4_uxrce.launch.py")
                ),
                launch_arguments={
                    "backend": LaunchConfiguration("px4_backend"),
                    "world": LaunchConfiguration("world"),
                    "interceptor_model": LaunchConfiguration("interceptor_model"),
                }.items(),
            ),
            Node(
                package="cuas_onboard",
                executable="onboard_node",
                name="onboard_node",
                output="screen",
                parameters=[
                    {
                        "t_coast_s": 2.0,
                        "r_seeker_m": 400.0,
                        "r_seeker_lock_m": 400.0,
                        "r_seeker_min_m": 25.0,
                        "geofence_radius_m": 1500.0,
                        "min_seeker_quality": 0.55,
                    }
                ],
                remappings=[
                    ("/cuas/ground/track_update", "/cuas/radio/track_update"),
                    ("/cuas/ground/operator_command", "/cuas/radio/operator_command"),
                ],
                condition=IfCondition(use_radio_bridge),
            ),
            Node(
                package="cuas_onboard",
                executable="onboard_node",
                name="onboard_node",
                output="screen",
                parameters=[
                    {
                        "t_coast_s": 2.0,
                        "r_seeker_m": 400.0,
                        "r_seeker_lock_m": 400.0,
                        "r_seeker_min_m": 25.0,
                        "geofence_radius_m": 1500.0,
                        "min_seeker_quality": 0.55,
                    }
                ],
                condition=UnlessCondition(use_radio_bridge),
            ),
            *mcu_and_payload_nodes(),
            Node(
                package="cuas_seeker",
                executable="mock_seeker_node",
                name="mock_seeker",
                output="screen",
                parameters=[{"enabled": seeker_enabled, "lock_range_m": 400.0}],
                condition=UnlessCondition(use_vision),
            ),
            Node(
                package="cuas_seeker",
                executable="synthetic_camera_node",
                name="synthetic_camera",
                output="screen",
                condition=IfCondition(use_vision),
            ),
            Node(
                package="cuas_seeker",
                executable="vision_node",
                name="cuas_seeker",
                output="screen",
                parameters=[{"backend": "opencv_blob", "fov_az_rad": 1.745, "fov_el_rad": 1.22}],
                condition=IfCondition(use_vision),
            ),
            Node(
                package="cuas_radio",
                executable="radio_bridge_node",
                name="radio_bridge",
                output="screen",
                parameters=[{"role": "loopback", "dest_host": "127.0.0.1"}],
                condition=IfCondition(use_radio_bridge),
            ),
            Node(
                package="cuas_bringup",
                executable="operator_panel.py",
                name="cuas_operator_panel",
                output="screen",
                arguments=["--port", LaunchConfiguration("operator_port")],
                condition=IfCondition(use_operator_panel),
            ),
            Node(
                package="cuas_ground",
                executable="ground_node",
                name="ground_node",
                output="screen",
                parameters=[
                    {
                        "auto_designate": auto_designate,
                        "auto_arm": auto_arm,
                        "auto_deadman": True,
                        "dropout_after_s": dropout_after_s,
                        "abort_after_s": abort_after_s,
                        "track_id": 42,
                        "ingest_mode": ingest_mode,
                        "inject_bird": ParameterValue(inject_bird, value_type=bool),
                        "uas_sigma_m": ParameterValue(uas_sigma_m, value_type=float),
                        "sil_asterix_cat": ParameterValue(
                            LaunchConfiguration("sil_asterix_cat"), value_type=str
                        ),
                        "radar_source": ingest_mode,
                        "radar_udp_port": 45210,
                        "http_port": ParameterValue(LaunchConfiguration("http_port"), value_type=int),
                    }
                ],
            ),
        ]
    )
