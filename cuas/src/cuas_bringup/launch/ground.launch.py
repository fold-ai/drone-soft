"""Ground station only: synthetic (or ASTERIX stub) radar, HITL, packed UDP TX.

ROS 2 / Cyclone stays on the LAN. TrackUpdate + abort ride packed UDP to the air radio.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    radar_source = LaunchConfiguration("radar_source")
    auto_designate = LaunchConfiguration("auto_designate")
    auto_arm = LaunchConfiguration("auto_arm")
    dest_host = LaunchConfiguration("dest_host")

    return LaunchDescription(
        [
            DeclareLaunchArgument("radar_source", default_value="synthetic"),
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
                        "http_port": 8090,
                        "asterix_port": 8600,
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
