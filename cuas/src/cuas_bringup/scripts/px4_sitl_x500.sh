#!/usr/bin/env bash
# Real PX4 SITL + Gazebo Harmonic X500 mule (not 10 km tailsitter).
# Recipe (Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic):
#   MicroXRCEAgent udp4 -p 8888
#   HEADLESS=1 PX4_SYS_AUTOSTART=4010 PX4_SIM_MODEL=gz_x500_mono_cam \
#     $PX4_AUTOPILOT_DIR/build/px4_sitl_default/bin/px4
# Then: ros2 launch cuas_bringup gz_l1.launch.py
# SITL disables UXRCE_DDS_SYNCT when ROS uses sim time.
# Virtual default does not run this script; px4_sitl_mock speaks the same /fmu topics.
# NET/INERT — no EMP/HPM.
set -euo pipefail
ROOT="${PX4_AUTOPILOT_DIR:-${PX4_DIR:-}}"
BIN="${PX4_BIN:-}"
if [[ -z "${BIN}" && -n "${ROOT}" ]]; then
  BIN="${ROOT}/build/px4_sitl_default/bin/px4"
fi
if [[ -z "${BIN}" || ! -x "${BIN}" ]]; then
  echo "set PX4_AUTOPILOT_DIR or PX4_BIN to a built px4_sitl binary" >&2
  exit 1
fi
if ! command -v MicroXRCEAgent >/dev/null; then
  echo "MicroXRCEAgent not on PATH (eProsima v2.4.3, udp4 -p 8888)" >&2
  exit 1
fi
export HEADLESS=1
export PX4_GZ_HEADLESS=1
export PX4_SYS_AUTOSTART="${PX4_SYS_AUTOSTART:-4010}"
export PX4_SIM_MODEL="${PX4_SIM_MODEL:-gz_x500_mono_cam}"
export PX4_GZ_WORLD="${PX4_GZ_WORLD:-default}"
export PX4_SIMULATOR=gz
echo "X500 is a camera mule only. NET/INERT — no EMP/HPM."
MicroXRCEAgent udp4 -p 8888 &
agent=$!
trap 'kill "${agent}" 2>/dev/null || true' EXIT
cd "$(dirname "$(dirname "${BIN}")")"
exec "${BIN}"
