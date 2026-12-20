"""SIL MCU inhibit board + payload_proxy, series-ANDed over a Unix socket.

Not a live EM weapon. NET/INERT only. Fail-closed if the MCU process is down.
"""

from __future__ import annotations

import os

from launch_ros.actions import Node


def mcu_socket_path(explicit: str | None = None) -> str:
    if explicit:
        return explicit
    return f"/tmp/cuas_mcu_inhibit_{os.getpid()}.sock"


def mcu_and_payload_nodes(socket_path: str | None = None) -> list[Node]:
    path = mcu_socket_path(socket_path)
    return [
        Node(
            package="cuas_onboard",
            executable="mcu_inhibit_node",
            name="mcu_inhibit",
            output="screen",
            parameters=[{"socket_path": path, "watchdog_s": 0.10}],
        ),
        Node(
            package="cuas_onboard",
            executable="payload_proxy_node",
            name="payload_proxy",
            output="screen",
            parameters=[{"mcu_socket_path": path, "mcu_watchdog_s": 0.10}],
        ),
    ]
