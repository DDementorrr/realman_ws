#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source scripts/source_sim_env.sh
set -u

usage() {
  echo 'Usage: bash scripts/inspection_sim/run_mobile_multistation_auto.sh SCENE_DIR [EXPERIMENT_NAME [MAP_DATA [IK_CONFIG]]]' >&2
  exit 1
}
[[ $# -ge 1 && $# -le 4 ]] || usage
scene_dir="$(realpath "$1")"
experiment_name="${2:-mobile-multistation}"
map_data="${3:-data/reachability/mobile-rm65-20261118}"
ik_config="${4:-config/experiments/simulation/mobile_inspection_baseline.json}"
[[ "$experiment_name" =~ ^[A-Za-z0-9][A-Za-z0-9._-]*$ ]] || usage
[[ "$ROS_DOMAIN_ID" == 86 ]] || { echo 'ROS_DOMAIN_ID must be 86' >&2; exit 1; }
[[ -f "$scene_dir/scene.sdf" && -f "$scene_dir/collision_map.json" ]] || usage
[[ -f "$map_data/rm4d.npz" && -f "$map_data/manifest.json" ]] || {
  echo "Missing RM4D map: $map_data" >&2
  exit 1
}
[[ -f "$ik_config" ]] || { echo "Missing IK config: $ik_config" >&2; exit 1; }
shopt -s nullglob
marker_images=("$scene_dir"/id*.png)
shopt -u nullglob
((${#marker_images[@]} > 0)) || { echo "No target marker images in $scene_dir" >&2; exit 1; }

mkdir -p records
output_base="records/${experiment_name}-multistation-$(date +%Y%m%d-%H%M)"
output="$output_base"
suffix=2
while ! mkdir "$output" 2>/dev/null; do
  [[ -e "$output" ]] || { echo "Cannot create output: $output" >&2; exit 1; }
  output="${output_base}-$(printf '%02d' "$suffix")"
  ((suffix+=1))
done
cp "$ik_config" "$output/optimization_config.json"
python3 - "$output/session.json" "$scene_dir" "${#marker_images[@]}" "$map_data" "$ik_config" <<'PY'
import hashlib
import json
import subprocess
import sys
from pathlib import Path

output = Path(sys.argv[1])
scene = Path(sys.argv[2])
count = int(sys.argv[3])
map_data = Path(sys.argv[4])
config = Path(sys.argv[5])
session = {
    'task': 'multistation_mobile_inspection_simulation',
    'scene_directory': str(scene.resolve()),
    'scene_sha256': hashlib.sha256((scene / 'scene.sdf').read_bytes()).hexdigest(),
    'collision_map_sha256': hashlib.sha256((scene / 'collision_map.json').read_bytes()).hexdigest(),
    'target_count_from_scene_marker_images': count,
    'map_directory': str(map_data.resolve()),
    'map_manifest_sha256': hashlib.sha256((map_data / 'manifest.json').read_bytes()).hexdigest(),
    'optimization_config': str(config.resolve()),
    'optimization_config_sha256': hashlib.sha256(config.read_bytes()).hexdigest(),
    'optimization': json.loads(config.read_text()),
    'git_revision': subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
}
output.write_text(json.dumps(session, ensure_ascii=False, indent=2) + '\n')
PY

set +e
bash scripts/inspection_sim/run_mobile_multistation.sh "$scene_dir" \
  "${#marker_images[@]}" "$output/task" "$map_data" "$ik_config" --multi-station \
  > "$output/run.log" 2>&1
task_result=$?
set -e
printf '%s\n' "$task_result" > "$output/task_exit_code"

set +e
python3 scripts/inspection_sim/score_mobile_multistation.py "$scene_dir" "$output/task" \
  > "$output/score.json"
score_result=$?
set -e
printf '%s\n' "$score_result" > "$output/score_exit_code"

result="$score_result"
if (( task_result != 0 )); then result="$task_result"; fi
printf '%s\n' "$result" > "$output/exit_code"
echo "multistation exit=$result output=$output"
exit "$result"
