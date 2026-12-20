"""PX4 uXRCE-DDS backend for SIL.

Default (virtual): px4_uxrce_adapter + px4_sitl_mock speaking /fmu/in and
/fmu/out — the same topics MicroXRCEAgent exposes from PX4 SITL.

Real Gazebo Harmonic X500 mule when PX4_AUTOPILOT_DIR (or PX4_BIN) is set
and MicroXRCEAgent is on PATH:

  MicroXRCEAgent udp4 -p 8888
  HEADLESS=1 PX4_SYS_AUTOSTART=4010 PX4_SIM_MODEL=gz_x500_mono_cam \\
    $PX4_AUTOPILOT_DIR/build/px4_sitl_default/bin/px4

X500 is a camera/FOV mule, not the 10 km tailsitter. No EMP/HPM.
Fallback: backend:=sink keeps the point-mass OffboardSink.
"""

from __future__ import annotations

import os
import shutil

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _truthy(value: str) -> bool:
    return value.strip().lower() in ("1", "true", "yes", "on")


def _px4_bin() -> str:
    explicit = os.environ.get("PX4_BIN", "")
    if explicit and os.path.isfile(explicit):
        return explicit
    root = os.environ.get("PX4_AUTOPILOT_DIR", os.environ.get("PX4_DIR", ""))
    if not root:
        return ""
    candidate = os.path.join(root, "build", "px4_sitl_default", "bin", "px4")
    return candidate if os.path.isfile(candidate) else ""


def _build(context, *args, **kwargs):
    backend = LaunchConfiguration("backend").perform(context)
    canister = _truthy(LaunchConfiguration("canister_enabled").perform(context))
    start_n = float(LaunchConfiguration("start_n").perform(context))
    start_e = float(LaunchConfiguration("start_e").perform(context))
    start_d = float(LaunchConfiguration("start_d").perform(context))
    eject = float(LaunchConfiguration("eject_vd_mps").perform(context))
    model = LaunchConfiguration("interceptor_model").perform(context)
    world = LaunchConfiguration("world").perform(context)
    autostart = LaunchConfiguration("px4_sys_autostart").perform(context)

    kmh_to_mps = 1000.0 / 3600.0
    params = {
        "start_n": start_n,
        "start_e": start_e,
        "start_d": start_d,
        "canister_enabled": canister,
        "eject_vd_mps": eject,
        "v_max_mps": 600.0 * kmh_to_mps,
        "a_max_mps2": 25.0,
    }

    if backend == "none":
        return [LogInfo(msg="px4 backend: none (adapter already launched)")]

    if backend == "sink":
        return [
            LogInfo(msg="px4 backend: OffboardSink point-mass (no /fmu topics)"),
            Node(
                package="cuas_px4_adapter",
                executable="px4_offboard_sink",
                name="px4_offboard_sink",
                output="screen",
                parameters=[params],
            ),
        ]

    actions = [
        Node(
            package="cuas_px4_adapter",
            executable="px4_uxrce_adapter",
            name="px4_uxrce_adapter",
            output="screen",
            parameters=[{"canister_enabled": canister, "rate_hz": 50.0, "heartbeat_hz": 10.0}],
        )
    ]

    px4 = _px4_bin()
    agent = shutil.which("MicroXRCEAgent")
    if px4 and agent:
        px4_cwd = os.path.dirname(os.path.dirname(px4))  # .../px4_sitl_default
        env = dict(os.environ)
        env.update(
            {
                "HEADLESS": "1",
                "PX4_GZ_HEADLESS": "1",
                "PX4_SYS_AUTOSTART": autostart,
                "PX4_SIM_MODEL": model,
                "PX4_GZ_WORLD": world,
                "PX4_SIMULATOR": "gz",
            }
        )
        actions.extend(
            [
                LogInfo(
                    msg=(
                        f"px4 backend: real SITL {model} via {agent} udp4 -p 8888 and {px4} "
                        "(X500 mule, not 10 km tailsitter)"
                    )
                ),
                ExecuteProcess(cmd=[agent, "udp4", "-p", "8888"], output="screen"),
                ExecuteProcess(cmd=[px4], cwd=px4_cwd, additional_env=env, output="screen"),
            ]
        )
        return actions

    actions.extend(
        [
            LogInfo(
                msg=(
                    "px4 backend: virtual uXRCE-DDS (px4_sitl_mock). "
                    "Set PX4_AUTOPILOT_DIR and install MicroXRCEAgent for Gazebo Harmonic SITL."
                )
            ),
            Node(
                package="cuas_px4_adapter",
                executable="px4_sitl_mock",
                name="px4_sitl_mock",
                output="screen",
                parameters=[params],
            ),
        ]
    )
    extra = os.environ.get("PX4_GZ_LAUNCH", "")
    if extra and os.path.isfile(extra):
        from launch.actions import IncludeLaunchDescription
        from launch.launch_description_sources import PythonLaunchDescriptionSource

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(extra),
                launch_arguments={"world": world}.items(),
            )
        )
    return actions


def generate_launch_description() -> LaunchDescription:
    default_backend = os.environ.get("CUAS_PX4_BACKEND", "uxrce")
    return LaunchDescription(
        [
            DeclareLaunchArgument("backend", default_value=default_backend),
            DeclareLaunchArgument("canister_enabled", default_value="false"),
            DeclareLaunchArgument("start_n", default_value="0.0"),
            DeclareLaunchArgument("start_e", default_value="0.0"),
            DeclareLaunchArgument("start_d", default_value="-5.0"),
            DeclareLaunchArgument("eject_vd_mps", default_value="-18.0"),
            DeclareLaunchArgument(
                "interceptor_model",
                default_value="gz_x500_mono_cam",
                description="SIL mule only — not the 10 km tailsitter",
            ),
            DeclareLaunchArgument("world", default_value="default"),
            DeclareLaunchArgument("px4_sys_autostart", default_value="4010"),
            OpaqueFunction(function=_build),
        ]
    )
