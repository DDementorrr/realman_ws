#!/usr/bin/env bash
# Explicit manual camera start, after Windows USB/IP attach and Linux permissions.
# Does NOT start rm_driver, enable the arm, or change firmware.
set -eo pipefail
hardware_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
camera_params="${REALMAN_SITE_CAMERA_PARAMS:-}"
[[ -n "$camera_params" && -r "$camera_params" ]] || {
  echo '请设置 REALMAN_SITE_CAMERA_PARAMS，指向拓展坞本地只读相机参数文件。' >&2
  exit 2
}
source "$hardware_ws/source_hardware_env.sh"
exec ros2 run realsense2_camera realsense2_camera_node --ros-args \
  -r __ns:=/ --params-file "$camera_params" "$@"
