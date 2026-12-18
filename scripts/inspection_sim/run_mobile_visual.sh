#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source scripts/source_sim_env.sh
set -u

if [[ "$(uname -r)" == *microsoft* ]]; then
  export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
  export GALLIUM_DRIVER="${GALLIUM_DRIVER:-llvmpipe}"
fi

usage() {
  echo 'Usage: bash scripts/inspection_sim/run_mobile_visual.sh {case1|case2|case3|case4} NEW_OUTPUT [MAP_DATA] [IK_CONFIG]' >&2
  exit 1
}
[[ $# -ge 2 && $# -le 4 ]] || usage
case "$1" in
  case1) point_seed=20261112; domain_seed=3; count=5; extra=() ;;
  case2) point_seed=20261113; domain_seed=12; count=4; extra=() ;;
  case3) point_seed=20261114; domain_seed=20; count=5; extra=() ;;
  case4) point_seed=20261115; domain_seed=32; count=4; extra=(--low-obstacle) ;;
  *) usage ;;
esac
[[ "$ROS_DOMAIN_ID" == 86 ]] || { echo 'ROS_DOMAIN_ID must be 86' >&2; exit 1; }
[[ ! -e "$2" ]] || { echo "Output already exists: $2" >&2; exit 1; }
map_data="${3:-data/reachability/mobile-rm65-20261118}"
ik_config="${4:-config/experiments/simulation/mobile_inspection_baseline.json}"
[[ -f "$map_data/rm4d.npz" && -f "$map_data/manifest.json" ]] || {
  echo "Missing RM4D map: $map_data" >&2
  exit 1
}
[[ -f "$ik_config" ]] || { echo "Missing IK config: $ik_config" >&2; exit 1; }

folder="$(realpath "$2")"
mkdir -p "$folder"
export GZ_PARTITION="mobile_inspection_visual_$$"
python3 scripts/inspection_sim/generate_scene.py --output "$folder/scene" \
  --seed "$point_seed" --domain-seed "$domain_seed" --count "$count" "${extra[@]}"

launch_pid=''
task_pid=''
scene_file="$folder/scene/scene.sdf"
descendants() {
  local parent="$1" child
  local children=()
  mapfile -t children < <(pgrep -P "$parent" 2>/dev/null || true)
  for child in "${children[@]}"; do
    descendants "$child"
  done
  printf '%s\n' "$parent"
}

wait_for_exit() {
  local pids=("$@") pid alive
  for _ in {1..30}; do
    alive=0
    for pid in "${pids[@]}"; do
      kill -0 "$pid" 2>/dev/null && alive=1
    done
    (( alive == 0 )) && return 0
    sleep .2
  done
  return 1
}

cleanup() {
  if [[ -n "$task_pid" ]]; then
    mapfile -t task_pids < <(descendants "$task_pid")
    kill -TERM "${task_pids[@]}" 2>/dev/null || true
    wait_for_exit "${task_pids[@]}" || kill -KILL "${task_pids[@]}" 2>/dev/null || true
    wait "$task_pid" 2>/dev/null || true
    task_pid=''
  fi
  if [[ -n "$launch_pid" ]]; then
    mapfile -t tree_pids < <(descendants "$launch_pid")
    kill -TERM "${tree_pids[@]}" 2>/dev/null || true
    kill -TERM -- "-$launch_pid" 2>/dev/null || true
    wait_for_exit "${tree_pids[@]}" || kill -KILL "${tree_pids[@]}" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null || true
    launch_pid=''
  fi
  mapfile -t scoped_pids < <(ps -eo pid=,args= | while read -r pid command; do
    [[ "$pid" == "$$" ]] && continue
    [[ "$command" == *"$scene_file"* ]] && printf '%s\n' "$pid"
  done)
  if ((${#scoped_pids[@]})); then
    kill -TERM "${scoped_pids[@]}" 2>/dev/null || true
    wait_for_exit "${scoped_pids[@]}" || kill -KILL "${scoped_pids[@]}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM
trap 'exit 130' INT TERM
setsid ros2 launch manipulation_bringup inspection_sim.launch.py \
  world_file:="$folder/scene/scene.sdf" mobile_base:=true headless:=false use_rviz:=true \
  > "$folder/launch.log" 2>&1 &
launch_pid=$!

set +e
(
  .venv-reachability/bin/python scripts/inspection_sim/run_mobile_inspection.py \
    --collision-map "$folder/scene/collision_map.json" --map-data "$map_data" \
    --count "$count" --output "$folder/run" --optimization-config "$ik_config" \
    2>&1 | tee "$folder/task.log"
  exit "${PIPESTATUS[0]}"
) &
task_pid=$!
wait "$task_pid"
result=$?
task_pid=''
set -e
printf '%s\n' "$result" > "$folder/exit_code"
echo "case=$1 exit=$result output=$folder"
exit "$result"
