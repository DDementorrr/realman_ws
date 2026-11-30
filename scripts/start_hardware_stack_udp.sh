#!/bin/bash
# 2026-11-13 实机硬件栈启动（UDP反馈已修复）

set -eo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
source source_hardware_env.sh
export ROS_DOMAIN_ID=43
export ROS_LOCALHOST_ONLY=1

echo "=== 实机硬件栈启动（UDP反馈） ==="
echo "域: $ROS_DOMAIN_ID"
echo "机械臂IP: 192.168.124.18"
echo "模式: UDP反馈（已修复端口转发）"
echo "手眼外参: Link6 Z+30mm（现场复核）"
echo ""

exec ros2 launch manipulation_bringup hardware.launch.py \
  start_driver:=true \
  driver_params:="$PWD/config/rm65_site_feedback.yaml" \
  start_camera:=true \
  start_aruco:=true \
  start_inspection:=true \
  camera_rviz:=true \
  allow_execution:=false \
  use_rviz:=true
