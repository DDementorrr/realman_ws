#!/usr/bin/env bash
# Explicit manual camera start, after Windows USB/IP attach and Linux permissions.
# Does NOT start rm_driver, enable the arm, or change firmware.
set -eo pipefail
hardware_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$hardware_ws/source_hardware_env.sh"
exec ros2 run realsense2_camera realsense2_camera_node --ros-args \
  -r __ns:=/ --params-file "$hardware_ws/config/d455_deployed.yaml" "$@"
