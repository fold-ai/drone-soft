"""Container-launch SIL: interceptor stowed in a ground canister.

Sequence (NET/INERT, no EMP/HPM):
  radar track → COP designate → HITL dead-man + ARM → hatch/open
  → vertical eject → PX4 offboard MIDCOURSE on packed-UDP uplink
  → seeker ACQUIRE/TERMINAL → evaluate_fire fail-closed (bird/person no fire)
  → FOV-loss COAST_SEEKER / REACQUIRE.
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
from mcu_payload import mcu_and_payload_nodes  # noqa: E402


def generate_launch_description() -> LaunchDescription:
    auto_designate = LaunchConfiguration("auto_designate")
    auto_arm = LaunchConfiguration("auto_arm")
    http_port = LaunchConfiguration("http_port")

    # Envelope is km/h; convert once. Nodes consume m/s.
    kmh_to_mps = 1000.0 / 3600.0
    interceptor_vmin_mps = 400.0 * kmh_to_mps
    interceptor_vmax_mps = 600.0 * kmh_to_mps
    hostile_kmh = 200.0  # inside 100–800 km/h UAS envelope
    hostile_vn_mps = -hostile_kmh * kmh_to_mps

    onboard_params = {
        "require_canister_launch": True,
        "t_coast_s": 2.0,
        "uplink_stale_s": 0.25,
        "r_seeker_m": 80.0,
        "r_seeker_lock_m": 80.0,
        "r_seeker_min_m": 1.0,
        "r_engage_m": 25.0,
        "geofence_radius_m": 2000.0,
        "v_min_mps": interceptor_vmin_mps,
        "v_max_mps": interceptor_vmax_mps,
        "use_apn": True,
        "min_seeker_quality": 0.25,
        "he_max_rad": 0.8,
        "closing_mps_min": 0.5,
        "t_coast_seeker_hold_s": 0.40,
        "t_coast_seeker_fallback_s": 0.80,
        "t_acq_window_s": 2.0,
    }

    return LaunchDescription(
        [
            DeclareLaunchArgument("auto_designate", default_value="true"),
            DeclareLaunchArgument("auto_arm", default_value="true"),
            DeclareLaunchArgument("http_port", default_value="8090"),
            DeclareLaunchArgument("record_mcap", default_value="true"),
            DeclareLaunchArgument("mcap_dir", default_value="/tmp/cuas_mcap"),
            DeclareLaunchArgument("mcap_case", default_value="container"),
            LogInfo(
                msg=(
                    "container SIL: stowed → GPS/att → designate+dead-man+ARM → hatch "
                    "→ eject → AIRBORNE → uXRCE-DDS Offboard MIDCOURSE → UAS lock "
                    "(no lock in tube; bird reject) → FOV coast"
                )
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory("cuas_bringup"),
                        "launch",
                        "px4_uxrce.launch.py",
                    )
                ),
                launch_arguments={
                    "backend": "uxrce",
                    "canister_enabled": "true",
                    "start_n": "0.0",
                    "start_e": "0.0",
                    "start_d": "0.2",
                    "eject_vd_mps": "-18.0",
                }.items(),
            ),
            Node(
                package="cuas_px4_adapter",
                executable="canister_node",
                name="canister_node",
                output="screen",
                parameters=[
                    {
                        "t_init_s": 0.35,
                        "t_hatch_s": 0.25,
                        "t_eject_s": 0.40,
                        "eject_vd_mps": -18.0,
                    }
                ],
            ),
            Node(
                package="cuas_onboard",
                executable="onboard_node",
                name="onboard_node",
                output="screen",
                parameters=[onboard_params],
                remappings=[
                    ("/cuas/ground/track_update", "/cuas/radio/track_update"),
                    ("/cuas/ground/operator_command", "/cuas/radio/operator_command"),
                ],
            ),
            *mcu_and_payload_nodes(),
            Node(
                package="cuas_seeker",
                executable="synthetic_camera_node",
                name="synthetic_camera",
                output="screen",
                parameters=[
                    {
                        "require_canister_launch": True,
                        "wingspan_m": 2.0,
                        "clamp_1_3m_drone": True,
                        "bird_enabled": True,
                        "bird_wingspan_m": 0.90,
                        "bird_az_offset_rad": 0.42,
                        "fov_loss_after_lock_s": 0.55,
                        "fov_loss_duration_s": 1.15,
                    }
                ],
            ),
            Node(
                package="cuas_seeker",
                executable="vision_node",
                name="cuas_seeker",
                output="screen",
                parameters=[
                    {
                        "require_canister_launch": True,
                        "backend": "opencv_blob",
                        "fov_az_rad": 1.745,
                        "fov_el_rad": 1.22,
                        "r_seeker_min_m": 1.0,
                        "r_seeker_lock_m": 80.0,
                        "min_quality": 0.25,
                        "target_size_m": 2.0,
                        "lock_min_conf": 0.20,
                        "lock_min_box_side_px": 4.0,
                        "lock_min_box_area_px": 16.0,
                        "lock_quality_min": 0.20,
                    }
                ],
            ),
            Node(
                package="cuas_radio",
                executable="radio_bridge_node",
                name="radio_bridge",
                output="screen",
                parameters=[
                    {
                        "role": "loopback",
                        "dest_host": "127.0.0.1",
                        "dest_port": 45220,
                        "bind_port": 45220,
                    }
                ],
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
                        "track_id": 42,
                        "classification": 1,
                        "radar_source": "synthetic",
                        "ingest_mode": "synthetic",
                        "inject_bird": True,
                        "uas_sigma_m": 2.0,
                        "http_port": http_port,
                        "target_n": 1600.0,
                        "target_e": 80.0,
                        "target_d": -80.0,
                        "target_vn": hostile_vn_mps,
                        "target_ve": 0.0,
                        "target_vd": 0.0,
                        "bird_n": 22.0,
                        "bird_e": 12.0,
                        "bird_d": -6.0,
                    }
                ],
            ),
            Node(
                package="cuas_bringup",
                executable="record_cop_mcap.py",
                name="cop_mcap_recorder",
                output="screen",
                parameters=[
                    {
                        "output_dir": LaunchConfiguration("mcap_dir"),
                        "case_id": LaunchConfiguration("mcap_case"),
                        "http_port": http_port,
                    }
                ],
                condition=IfCondition(LaunchConfiguration("record_mcap")),
            ),
        ]
    )
