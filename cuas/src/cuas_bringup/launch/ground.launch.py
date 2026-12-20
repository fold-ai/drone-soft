"""Ground station: configurable radar ingest, HITL, packed UDP TX.

ROS 2 / Cyclone stays on the LAN. TrackUpdate + abort/RTB ride packed UDP to the air radio.
ingest_mode: synthetic (default) | sil_radar (UDP CAT 048/062 loopback) | udp (live JSON or ASTERIX).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    radar_source = LaunchConfiguration("radar_source")
    auto_designate = LaunchConfiguration("auto_designate")
    auto_arm = LaunchConfiguration("auto_arm")
    dest_host = LaunchConfiguration("dest_host")

    return LaunchDescription(
        [
            DeclareLaunchArgument("radar_source", default_value="synthetic"),
            DeclareLaunchArgument("ingest_mode", default_value="synthetic"),
            DeclareLaunchArgument("sil_asterix_cat", default_value="62"),
            DeclareLaunchArgument("inject_bird", default_value="true"),
            DeclareLaunchArgument("auto_designate", default_value="false"),
            DeclareLaunchArgument("auto_arm", default_value="false"),
            DeclareLaunchArgument("dest_host", default_value="127.0.0.1"),
            Node(
                package="cuas_ground",
                executable="ground_node",
                name="ground_node",
                output="screen",
                parameters=[
                    {
                        "auto_designate": auto_designate,
                        "auto_arm": auto_arm,
                        "radar_source": radar_source,
                        "ingest_mode": LaunchConfiguration("ingest_mode"),
                        "sil_asterix_cat": LaunchConfiguration("sil_asterix_cat"),
                        "inject_bird": ParameterValue(LaunchConfiguration("inject_bird"), value_type=bool),
                        "http_port": 8090,
                        "http_bind": "127.0.0.1",
                        "asterix_port": 8600,
                        "radar_udp_port": 45210,
                        "rate_hz": 20.0,
                        "site_clear": True,
                    }
                ],
            ),
            Node(
                package="cuas_radio",
                executable="radio_bridge_node",
                name="radio_bridge_tx",
                output="screen",
                parameters=[
                    {
                        "role": "tx",
                        "dest_host": dest_host,
                        "dest_port": 45200,
                    }
                ],
            ),
        ]
    )
