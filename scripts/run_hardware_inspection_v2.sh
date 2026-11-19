#!/usr/bin/env bash
# Normal inspection prompts for EXECUTE; --preview is a separate non-moving test.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source source_hardware_env.sh
export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1
inspection_out="$PWD/records/hardware-inspection-$(date +%Y%m%d-%H%M%S)"
echo "输出: $inspection_out; MoveJ 15%; 默认正常巡检，输入EXECUTE后运动；--preview仅生成概览。"
python3 -m inspection_pkg.hardware_auto_inspection_v2 --output "$inspection_out" "$@"
