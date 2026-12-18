#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source scripts/source_sim_env.sh
set -u

usage() {
  echo 'Usage: bash scripts/inspection_sim/run_mobile_scan_only.sh SCENE_DIR NEW_SCAN_OUTPUT [MAP_DATA] [IK_CONFIG]' >&2
  exit 1
}
[[ $# -ge 2 && $# -le 4 ]] || usage
scene_dir="$(realpath "$1")"
output="$2"
map_data="${3:-data/reachability/mobile-rm65-20261118}"
ik_config="${4:-config/experiments/simulation/mobile_inspection_baseline.json}"
[[ "$ROS_DOMAIN_ID" == 86 ]] || { echo 'ROS_DOMAIN_ID must be 86' >&2; exit 1; }
[[ ! -e "$output" ]] || { echo "Output already exists: $output" >&2; exit 1; }
[[ -f "$scene_dir/scene.sdf" && -f "$scene_dir/collision_map.json" ]] || usage
[[ -f "$map_data/rm4d.npz" && -f "$map_data/manifest.json" ]] || { echo "Missing RM4D map: $map_data" >&2; exit 1; }
[[ -f "$ik_config" ]] || { echo "Missing IK config: $ik_config" >&2; exit 1; }
mkdir -p "$(dirname "$output")"
output="$(realpath -m "$output")"
mkdir "$output"
export GZ_PARTITION="mobile_scan_only_$$_$(basename "$(dirname "$scene_dir")")"
launch_pid=''
cleanup() {
  if [[ -n "$launch_pid" ]]; then
    kill -INT -- "-$launch_pid" 2>/dev/null || kill -INT "$launch_pid" 2>/dev/null || true
    for _ in {1..30}; do
      kill -0 "$launch_pid" 2>/dev/null || break
      sleep .2
    done
    kill -TERM -- "-$launch_pid" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null || true
    launch_pid=''
  fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
setsid ros2 launch manipulation_bringup inspection_sim.launch.py \
  world_file:="$scene_dir/scene.sdf" mobile_base:=true > "$output/launch.log" 2>&1 &
launch_pid=$!
set +e
.venv-reachability/bin/python scripts/inspection_sim/run_mobile_inspection.py \
  --collision-map "$scene_dir/collision_map.json" --map-data "$map_data" \
  --count 4 --output "$output/run" --optimization-config "$ik_config" --scan-only \
  > "$output/task.log" 2>&1
result=$?
set -e
printf '%s\n' "$result" > "$output/exit_code"
echo "scan-only exit=$result output=$output"
exit "$result"
