#!/bin/bash
# 2026-11-13 实机自动巡检启动脚本

set -e

cd /home/ww/realman_ws
source source_hardware_env.sh
export ROS_DOMAIN_ID=43
export ROS_LOCALHOST_ONLY=1

# 创建输出目录
TIMESTAMP=$(date +%Y%m%d-%H%M%S)
OUTPUT_DIR="/home/ww/realman_ws/records/hardware-inspection-${TIMESTAMP}"
mkdir -p "$OUTPUT_DIR"

echo "=== 实机自动巡检 ==="
echo "输出目录: $OUTPUT_DIR"
echo "安全速度: 5%"
echo "目标ID: 0, 2, 8, 15"
echo ""
echo "请确认："
echo "  1. 硬件栈已启动（hardware.launch.py）"
echo "  2. RViz中可见机械臂和ArUco标记"
echo "  3. 现场无障碍物"
echo "  4. 准备好随时按急停"
echo ""
read -p "确认开始巡检? (y/N): " CONFIRM

if [[ "$CONFIRM" != "y" ]]; then
    echo "取消巡检"
    exit 0
fi

# 构建（如需要）
echo "检查包是否需要构建..."
if [[ ! -f install/inspection_pkg/lib/inspection_pkg/hardware_auto_inspection ]]; then
    echo "首次运行，正在构建..."
    colcon build --packages-select inspection_pkg --symlink-install
    source install/setup.bash
fi

# 运行
python3 src/inspection_pkg/inspection_pkg/hardware_auto_inspection.py \
  --ros-args \
  -p safe_speed_percent:=5 \
  -p max_speed_percent:=15 \
  -p collision_margin_deg:=5.0 \
  -p output_dir:="$OUTPUT_DIR" \
  -p target_ids:='[0, 2, 8, 15]' \
  -p visualization_preview:=true

echo ""
echo "巡检结束，结果保存在: $OUTPUT_DIR"
