#!/bin/bash
# 2026-11-13 单独启动并诊断驱动节点

set -e

cd /home/ww/realman_ws
source source_hardware_env.sh
export ROS_DOMAIN_ID=43
export ROS_LOCALHOST_ONLY=1

echo "=== 单独启动rm_driver诊断 ==="
echo ""
echo "配置："
echo "  机械臂IP: 192.168.124.18:8080"
echo "  UDP: 禁用（WSL环境）"
echo ""

# 单独启动driver，查看详细输出
ros2 run rm_driver rm_driver --ros-args \
  --params-file /home/ww/realman_ws/config/rm65_site_tcp_only.yaml \
  -r __ns:=/rm_driver
