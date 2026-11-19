#!/usr/bin/env bash
# One invocation owns its Gazebo launch and shuts it down on completion.
set -eo pipefail
inspection_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$inspection_root"
source scripts/source_sim_env.sh
set -u
inspection_output="${1:-records/inspection-sim-$(date +%Y%m%d-%H%M%S)}"
inspection_seed="${2:-20261112}"
inspection_count="${3:-5}"
read -r -a inspection_ids <<< "${4:-0 2 8 14 15}"
if [[ -e "$inspection_output" ]]; then
  echo "Output exists: $inspection_output" >&2
  exit 1
fi
if pgrep -f '^gz sim .*|^/opt/ros/humble/lib/moveit_ros_move_group/move_group ' >/dev/null; then
  echo 'An existing Gazebo/MoveIt process is running; use an empty simulation terminal/session.' >&2
  exit 1
fi
mkdir -p "$inspection_output"
inspection_output="$(realpath "$inspection_output")"
python3 scripts/inspection_sim/generate_scene.py --output "$inspection_output/scene" \
  --seed "$inspection_seed" --count "$inspection_count" --ids "${inspection_ids[@]}"
setsid ros2 launch manipulation_bringup inspection_sim.launch.py \
  world_file:="$inspection_output/scene/scene.sdf" > "$inspection_output/launch.log" 2>&1 &
inspection_launch_pid=$!
cleanup_inspection() {
  kill -INT -- "-$inspection_launch_pid" 2>/dev/null || true
  wait "$inspection_launch_pid" 2>/dev/null || true
}
trap cleanup_inspection EXIT INT TERM
inspection_result=0
.venv-reachability/bin/python scripts/inspection_sim/run_inspection.py \
  --output "$inspection_output/run" > "$inspection_output/task.log" 2>&1 || inspection_result=$?
if [[ -f "$inspection_output/run/comparison.csv" ]]; then
  .venv-reachability/bin/python scripts/inspection_sim/analyze.py \
    --run "$inspection_output/run" --truth "$inspection_output/scene/truth_scoring_only.json" || inspection_result=$?
fi
echo "Results: $inspection_output; task exit: $inspection_result"
exit "$inspection_result"
