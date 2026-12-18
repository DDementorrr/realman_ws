#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source scripts/source_sim_env.sh
set -u

usage() {
  echo 'Usage: bash scripts/inspection_sim/run_mobile_multistation.sh SCENE_DIR EXPECTED_COUNT NEW_OUTPUT [MAP_DATA [IK_CONFIG [MODE]]]' >&2
  echo '  MODE is the sixth positional argument: --multi-station (default) or --scan-only.' >&2
  echo '  To select --scan-only while using default map/config, pass "" "" --scan-only.' >&2
  exit 1
}
[[ $# -ge 3 && $# -le 6 ]] || usage
scene_dir="$(realpath "$1")"
count="$2"
[[ "$count" =~ ^[1-9][0-9]*$ ]] || usage
output="$3"
map_data="${4:-data/reachability/mobile-rm65-20261118}"
ik_config="${5:-config/experiments/simulation/mobile_inspection_baseline.json}"
mode="${6:---multi-station}"
[[ "$mode" == --multi-station || "$mode" == --scan-only ]] || usage
[[ "$ROS_DOMAIN_ID" == 86 ]] || { echo 'ROS_DOMAIN_ID must be 86' >&2; exit 1; }
[[ ! -e "$output" ]] || { echo "Output already exists: $output" >&2; exit 1; }
[[ -f "$scene_dir/scene.sdf" && -f "$scene_dir/collision_map.json" ]] || usage
[[ -f "$map_data/rm4d.npz" && -f "$map_data/manifest.json" ]] || { echo "Missing RM4D map: $map_data" >&2; exit 1; }
[[ -f "$ik_config" ]] || { echo "Missing IK config: $ik_config" >&2; exit 1; }
mkdir -p "$(dirname "$output")"
output="$(realpath -m "$output")"
mkdir "$output"
# 本机仿真不应发现网络上同域的 ROS 节点。
export ROS_LOCALHOST_ONLY=1
export GZ_PARTITION="mobile_multistation_$$_$(basename "$(dirname "$scene_dir")")"
launch_pid=''
task_pid=''
stop_group() {
  local pid="$1"
  kill -INT -- "-$pid" 2>/dev/null || true
  for _ in {1..30}; do
    kill -0 -- "-$pid" 2>/dev/null || break
    sleep .2
  done
  # launch 可能先退出，但同组的 Gazebo server 仍在运行。
  kill -TERM -- "-$pid" 2>/dev/null || true
  for _ in {1..15}; do
    ps -o stat= -g "$pid" | grep -q '^[^Z]' || break
    sleep .2
  done
  kill -KILL -- "-$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
}
cleanup() {
  if [[ -n "$task_pid" ]]; then
    stop_group "$task_pid"
  fi
  if [[ -n "$launch_pid" ]]; then
    stop_group "$launch_pid"
  fi
}
trap cleanup EXIT
trap 'printf "130\n" > "$output/exit_code"; exit 130' INT
trap 'printf "143\n" > "$output/exit_code"; exit 143' TERM
setsid ros2 launch manipulation_bringup inspection_sim.launch.py \
  world_file:="$scene_dir/scene.sdf" mobile_base:=true > "$output/launch.log" 2>&1 &
launch_pid=$!
set +e
# 大量小矩阵与同机渲染并行运行，避免每次求逆都唤醒整个 BLAS 线程池。
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 setsid .venv-reachability/bin/python scripts/inspection_sim/run_mobile_inspection.py \
  --collision-map "$scene_dir/collision_map.json" --map-data "$map_data" \
  --count "$count" --output "$output/run" --optimization-config "$ik_config" "$mode" \
  > "$output/task.log" 2>&1 &
task_pid=$!
wait "$task_pid"
result=$?
task_pid=''
set -e
printf '%s\n' "$result" > "$output/exit_code"
echo "multi-station exit=$result output=$output"
exit "$result"
