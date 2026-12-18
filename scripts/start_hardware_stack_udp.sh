#!/bin/bash
# 2026-11-13 实机硬件栈启动（UDP反馈已修复）

set -eo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
driver_params="${REALMAN_SITE_DRIVER_PARAMS:-}"
camera_params="${REALMAN_SITE_CAMERA_PARAMS:-}"
[[ -n "$driver_params" ]] || {
  echo '请设置 REALMAN_SITE_DRIVER_PARAMS，指向拓展坞本地的 RM65 参数文件。' >&2
  exit 2
}
[[ -n "$camera_params" ]] || {
  echo '请设置 REALMAN_SITE_CAMERA_PARAMS，指向拓展坞本地的相机参数文件。' >&2
  exit 2
}
for site_config in "$driver_params" "$camera_params"; do
  [[ -f "$site_config" && -r "$site_config" ]] || {
    echo '请先提供可读的现场驱动和相机配置文件。' >&2
    exit 2
  }
done
source source_hardware_env.sh
export ROS_DOMAIN_ID=43
export ROS_LOCALHOST_ONLY=1

echo "=== 实机硬件栈启动（UDP反馈） ==="
echo "域: $ROS_DOMAIN_ID"
echo "模式: UDP反馈（已修复端口转发）"
echo ""

exec ros2 launch rm65b_hardware_bringup hardware.launch.py \
  start_driver:=true \
  driver_params:="$driver_params" \
  camera_params:="$camera_params" \
  start_camera:=true \
  start_aruco:=true \
  start_inspection:=true \
  camera_rviz:=true \
  allow_execution:=false \
  use_rviz:=true
