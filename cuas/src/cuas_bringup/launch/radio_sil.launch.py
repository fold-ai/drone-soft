"""Packed-UDP radio SIL with delay/jitter/loss. Not loopback. Not live Silvus.

Ground DDS → radio TX → sil_udp_emu (10 km envelope) → radio RX → onboard.
A control datagram `BURST <s>` on the emu control port drops the hop long
enough for uplink_stale_s so the mode machine enters COAST_UPLINK, then
restores before t_coast_s abort.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    delay_ms = LaunchConfiguration("delay_ms")
    jitter_ms = LaunchConfiguration("jitter_ms")
    loss = LaunchConfiguration("loss")
    reorder = LaunchConfiguration("reorder")
    listen = LaunchConfiguration("listen")
    dest = LaunchConfiguration("dest")
    control_port = LaunchConfiguration("control_port")
    auto_designate = LaunchConfiguration("auto_designate")
    auto_arm = LaunchConfiguration("auto_arm")

    onboard_params = {
        "t_coast_s": 2.0,
        "uplink_stale_s": 0.25,
        "r_seeker_m": 80.0,
        "r_seeker_lock_m": 80.0,
        "r_seeker_min_m": 1.0,
        "he_max_rad": 0.8,
        "geofence_radius_m": 1500.0,
        "min_seeker_quality": 0.5,
        "require_canister_launch": False,
    }

    return LaunchDescription(
        [
            DeclareLaunchArgument("delay_ms", default_value="30.0"),
            DeclareLaunchArgument("jitter_ms", default_value="8.0"),
            DeclareLaunchArgument("loss", default_value="0.0"),
            DeclareLaunchArgument("reorder", default_value="0.02"),
            DeclareLaunchArgument("listen", default_value="127.0.0.1:45310"),
            DeclareLaunchArgument("dest", default_value="127.0.0.1:45311"),
            DeclareLaunchArgument("tx_port", default_value="45310"),
            DeclareLaunchArgument("rx_port", default_value="45311"),
            DeclareLaunchArgument("control_port", default_value="45319"),
            DeclareLaunchArgument("auto_designate", default_value="false"),
            DeclareLaunchArgument("auto_arm", default_value="false"),
            LogInfo(
                msg=(
                    "radio SIL: packed UDP TX → delay/jitter/loss emu → RX "
                    "(not loopback, not Silvus)"
                )
            ),
            Node(
                package="cuas_px4_adapter",
                executable="px4_offboard_sink",
                name="px4_offboard_sink",
                output="screen",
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
            Node(
                package="cuas_onboard",
                executable="payload_proxy_node",
                name="payload_proxy",
                output="screen",
            ),
            ExecuteProcess(
                cmd=[
                    os.path.join(get_package_prefix("cuas_radio"), "lib", "cuas_radio", "sil_udp_emu.py"),
                    "--listen",
                    listen,
                    "--dest",
                    dest,
                    "--delay-ms",
                    delay_ms,
                    "--jitter-ms",
                    jitter_ms,
                    "--loss",
                    loss,
                    "--reorder",
                    reorder,
                    "--control-port",
                    control_port,
                    "--seed",
                    "1",
                ],
                name="sil_udp_emu",
                output="screen",
            ),
            Node(
                package="cuas_radio",
                executable="radio_bridge_node",
                name="radio_bridge_tx",
                output="screen",
                parameters=[
                    {
                        "role": "tx",
                        "dest_host": "127.0.0.1",
                        "dest_port": ParameterValue(LaunchConfiguration("tx_port"), value_type=int),
                    }
                ],
            ),
            Node(
                package="cuas_radio",
                executable="radio_bridge_node",
                name="radio_bridge_rx",
                output="screen",
                parameters=[
                    {
                        "role": "rx",
                        "bind_port": ParameterValue(LaunchConfiguration("rx_port"), value_type=int),
                        "dest_host": "127.0.0.1",
                        "dest_port": ParameterValue(LaunchConfiguration("rx_port"), value_type=int),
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
                        "dropout_after_s": 0.0,
                        "dropout_restore_after_s": 0.0,
                        "track_id": 42,
                        "classification": 1,
                        "radar_source": "synthetic",
                        "ingest_mode": "synthetic",
                        "http_port": 0,
                        "target_n": 80.0,
                        "target_e": 0.0,
                        "target_d": -16.0,
                        "target_vn": -8.0,
                        "target_ve": 0.0,
                    }
                ],
            ),
        ]
    )
