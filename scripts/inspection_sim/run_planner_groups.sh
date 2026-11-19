#!/usr/bin/env bash
# 多组随机点的视觉巡检与规划器比较；仅仿真域86，每组拥有独立进程组。
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source scripts/source_sim_env.sh
inspection_batch="${1:-records/planner-groups-20261114}"
if [[ -e "$inspection_batch" ]]; then echo "目录已存在: $inspection_batch" >&2; exit 1; fi
if pgrep -f '^gz sim |^/opt/ros/humble/lib/moveit_ros_move_group/move_group ' >/dev/null; then
  echo '已有仿真，请先停止该会话' >&2; exit 1
fi
mkdir -p "$inspection_batch"
inspection_batch="$(realpath "$inspection_batch")"
inspection_launch_pid=''
cleanup_inspection_group() {
  if [[ -n "$inspection_launch_pid" ]]; then
    kill -INT -- "-$inspection_launch_pid" 2>/dev/null || true
    wait "$inspection_launch_pid" 2>/dev/null || true
    inspection_launch_pid=''
  fi
}
trap cleanup_inspection_group EXIT INT TERM
for inspection_spec in '20261115 0.40' '20261116 0.65'; do
  read -r inspection_seed inspection_distance <<< "$inspection_spec"
  inspection_group="$inspection_batch/seed-$inspection_seed"
  mkdir -p "$inspection_group"
  .venv-reachability/bin/python scripts/inspection_sim/generate_scene.py --output "$inspection_group/scene" --seed "$inspection_seed" --count 5 --ids 0 2 8 14 15
  setsid ros2 launch manipulation_bringup inspection_sim.launch.py world_file:="$inspection_group/scene/scene.sdf" > "$inspection_group/launch.log" 2>&1 &
  inspection_launch_pid=$!
  printf '%s\n' "$inspection_launch_pid" > "$inspection_group/launch.pid"
  # 服务和图像由巡检节点等待，不以固定休眠代替链路就绪判断。
  .venv-reachability/bin/python scripts/inspection_sim/run_inspection.py --output "$inspection_group/visual" --modes legacy_movej --distance "$inspection_distance" --budget 15 --max-candidates 400 > "$inspection_group/task.log" 2>&1 || echo "视觉巡检存在未完成目标，保留原因: $inspection_group"
  .venv-reachability/bin/python scripts/inspection_sim/benchmark_planners.py --visual-run "$inspection_group/visual" --output "$inspection_group/benchmark" --repeats 3 --planning-time 1 --execute > "$inspection_group/benchmark.log" 2>&1 || echo "比较存在未完成项: $inspection_group"
  cleanup_inspection_group
 done
