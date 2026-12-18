#!/bin/bash
# 2026-11-13 单独启动并诊断驱动节点

set -e

cd /home/ww/realman_ws
driver_params="${REALMAN_SITE_TCP_ONLY_PARAMS:-}"
[[ -n "$driver_params" && -r "$driver_params" ]] || {
  echo '请设置 REALMAN_SITE_TCP_ONLY_PARAMS，指向拓展坞本地 TCP-only 诊断参数文件。' >&2
  exit 2
}
source source_hardware_env.sh
export ROS_DOMAIN_ID=43
export ROS_LOCALHOST_ONLY=1

echo "=== 单独启动rm_driver诊断 ==="
echo ""
echo "配置："
echo "  参数文件: $driver_params"
echo "  UDP: TCP-only 负例配置"
echo ""

# 单独启动driver，查看详细输出
ros2 run rm_driver rm_driver --ros-args \
  --params-file "$driver_params" \
  -r __ns:=/rm_driver
