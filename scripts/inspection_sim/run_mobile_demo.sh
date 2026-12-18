#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source scripts/source_sim_env.sh
set -u

usage() {
  echo 'Usage: bash scripts/inspection_sim/run_mobile_demo.sh {case1|case2|case3|case4|all} NEW_OUTPUT [MAP_DATA] [IK_CONFIG]' >&2
  exit 1
}
[[ $# -ge 2 && $# -le 4 ]] || usage
case "$1" in
  case1|case2|case3|case4) cases=("$1") ;;
  all) cases=(case1 case2 case3 case4) ;;
  *) usage ;;
esac
[[ "$ROS_DOMAIN_ID" == 86 ]] || usage
[[ ! -e "$2" ]] || { echo "Output already exists: $2" >&2; exit 1; }
map_data="${3:-data/reachability/mobile-rm65-20261118}"
ik_config="${4:-config/experiments/simulation/mobile_inspection_baseline.json}"
[[ -f "$map_data/rm4d.npz" && -f "$map_data/manifest.json" ]] || { echo "Missing RM4D map: $map_data" >&2; exit 1; }
[[ -f "$ik_config" ]] || { echo "Missing IK config: $ik_config" >&2; exit 1; }
capture_args=()
if [[ "${CAPTURE_CANDIDATE_POOL:-0}" == 1 ]]; then
  capture_args=(--capture-candidate-pool)
elif [[ "${CAPTURE_CANDIDATE_POOL:-0}" != 0 ]]; then
  echo 'CAPTURE_CANDIDATE_POOL must be 0 or 1' >&2
  exit 1
fi
candidate_ik_args=()
if [[ -n "${CANDIDATE_POOL_IK:-}" ]]; then
  [[ -f "$CANDIDATE_POOL_IK" ]] || { echo "Missing candidate pool: $CANDIDATE_POOL_IK" >&2; exit 1; }
  [[ -n "${CANDIDATE_POOL_STATION_DATA:-}" && -f "$CANDIDATE_POOL_STATION_DATA" ]] || {
    echo 'CANDIDATE_POOL_STATION_DATA must name selected_station.json' >&2; exit 1;
  }
  candidate_ik_args=(--candidate-pool-ik "$CANDIDATE_POOL_IK"
    --selected-station-data "$CANDIDATE_POOL_STATION_DATA")
  if [[ "${CANDIDATE_NOMINATION_REPLAY:-0}" == 1 ]]; then
    candidate_ik_args+=(--candidate-nomination-replay)
  fi
  if [[ "${CANDIDATE_UNIQUE_STATION_REPLAY:-0}" == 1 ]]; then
    candidate_ik_args+=(--candidate-nomination-replay --candidate-unique-station-replay)
  fi
  if [[ "${CANDIDATE_REPEATABILITY:-0}" == 1 ]]; then
    candidate_ik_args+=(--candidate-repeatability
      --candidate-repeat-count "${CANDIDATE_REPEAT_COUNT:-3}"
      --candidate-repeat-seed "${CANDIDATE_REPEAT_SEED:-20261201}")
  fi
  if [[ -n "${CANDIDATE_STRATEGIES:-}" ]]; then
    candidate_ik_args+=(--candidate-strategies "$CANDIDATE_STRATEGIES")
  fi
fi
mkdir -p "$2"
output="$(realpath "$2")"
launch_pid=''
task_pid=''
scene_file=''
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
    kill -INT -- "-$launch_pid" 2>/dev/null || kill -INT "${tree_pids[@]}" 2>/dev/null || true
    if ! wait_for_exit "${tree_pids[@]}"; then
      kill -TERM "${tree_pids[@]}" 2>/dev/null || true
      kill -TERM -- "-$launch_pid" 2>/dev/null || true
      wait_for_exit "${tree_pids[@]}" || kill -KILL "${tree_pids[@]}" 2>/dev/null || true
    fi
    wait "$launch_pid" 2>/dev/null || true
    launch_pid=''
  fi
  # Gazebo may reparent its server when ros2 launch exits. Match only the
  # scene started by this case so an unrelated ROS session is untouched.
  if [[ -n "$scene_file" ]]; then
    mapfile -t scoped_pids < <(ps -eo pid=,args= | while read -r pid command; do
      [[ "$pid" == "$$" ]] && continue
      [[ "$command" == *"$scene_file"* ]] && printf '%s\n' "$pid"
    done)
    if ((${#scoped_pids[@]})); then
      kill -INT "${scoped_pids[@]}" 2>/dev/null || true
      if ! wait_for_exit "${scoped_pids[@]}"; then
        kill -TERM "${scoped_pids[@]}" 2>/dev/null || true
        wait_for_exit "${scoped_pids[@]}" || kill -KILL "${scoped_pids[@]}" 2>/dev/null || true
      fi
    fi
    scene_file=''
  fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM

for name in "${cases[@]}"; do
  case "$name" in
    case1) point_seed=20261112; domain_seed=3; count=5; extra=() ;;
    case2) point_seed=20261113; domain_seed=12; count=4; extra=() ;;
    case3) point_seed=20261114; domain_seed=20; count=5; extra=() ;;
    case4) point_seed=20261115; domain_seed=32; count=4; extra=(--low-obstacle) ;;
  esac
  folder="$output/$name"
  mkdir "$folder"
  scene_file="$folder/scene/scene.sdf"
  export GZ_PARTITION="mobile_inspection_$$_${name}"
  python3 scripts/inspection_sim/generate_scene.py --output "$folder/scene" \
    --seed "$point_seed" --domain-seed "$domain_seed" --count "$count" "${extra[@]}"
  setsid ros2 launch manipulation_bringup inspection_sim.launch.py \
    world_file:="$folder/scene/scene.sdf" mobile_base:=true > "$folder/launch.log" 2>&1 &
  launch_pid=$!
  result=0
  (
    .venv-reachability/bin/python scripts/inspection_sim/run_mobile_inspection.py \
      --collision-map "$folder/scene/collision_map.json" --map-data "$map_data" \
      --count "$count" --output "$folder/run" --optimization-config "$ik_config" \
      "${capture_args[@]}" \
      "${candidate_ik_args[@]}" \
      > "$folder/task.log" 2>&1
  ) &
  task_pid=$!
  wait "$task_pid" || result=$?
  task_pid=''
  printf '%s\n' "$result" > "$folder/exit_code"
  cleanup
  echo "$name: exit $result; $folder"
  if [[ -n "${CANDIDATE_POOL_IK:-}" && "$result" != 0 ]]; then
    exit "$result"
  fi
done
if [[ -z "${CANDIDATE_POOL_IK:-}" ]]; then
  python3 scripts/inspection_sim/score_mobile_cases.py "$output" "${cases[@]}"
fi
