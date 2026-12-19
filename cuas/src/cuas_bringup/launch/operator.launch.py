"""HITL operator panel: HTML on :8088 plus Foxglove layout JSON.

Does not start the SIL stack. Pair with sil.launch.py (auto_designate:=false
auto_arm:=false so the panel owns designate/arm/abort).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("port", default_value="8088"),
            Node(
                package="cuas_bringup",
                executable="operator_panel.py",
                name="cuas_operator_panel",
                output="screen",
                arguments=["--port", LaunchConfiguration("port")],
            ),
        ]
    )
