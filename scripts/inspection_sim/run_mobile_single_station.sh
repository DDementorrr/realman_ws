#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source scripts/source_sim_env.sh
set -u

usage() {
  echo 'Usage: bash scripts/inspection_sim/run_mobile_single_station.sh {case1|case2|case3|case4} [EXPERIMENT_NAME [MAP_DATA [IK_CONFIG]]]' >&2
  exit 1
}
[[ $# -ge 1 && $# -le 4 ]] || usage
case_name="$1"
case "$case_name" in case1|case2|case3|case4) ;; *) usage ;; esac
experiment_name="${2:-mobile-single}"
map_data="${3:-data/reachability/mobile-rm65-20261118}"
ik_config="${4:-config/experiments/simulation/mobile_inspection_baseline.json}"
[[ "$experiment_name" =~ ^[A-Za-z0-9][A-Za-z0-9._-]*$ ]] || usage
[[ "$ROS_DOMAIN_ID" == 86 ]] || { echo 'ROS_DOMAIN_ID must be 86' >&2; exit 1; }
[[ -f "$map_data/rm4d.npz" && -f "$map_data/manifest.json" ]] || {
  echo "Missing RM4D map: $map_data" >&2
  exit 1
}
[[ -f "$ik_config" ]] || { echo "Missing IK config: $ik_config" >&2; exit 1; }

mkdir -p records
output_base="records/${experiment_name}-single-$(date +%Y%m%d-%H%M)"
output="$output_base"
suffix=2
while ! mkdir "$output" 2>/dev/null; do
  [[ -e "$output" ]] || { echo "Cannot create output: $output" >&2; exit 1; }
  output="${output_base}-$(printf '%02d' "$suffix")"
  ((suffix+=1))
done
cp "$ik_config" "$output/optimization_config.json"
python3 - "$output/session.json" "$case_name" "$map_data" "$ik_config" <<'PY'
import hashlib
import json
import subprocess
import sys
from pathlib import Path

output, case_name, map_data, config = map(Path, sys.argv[1:])
data = json.loads(config.read_text())
case = {
    'case1': {'point_seed': 20261112, 'domain_seed': 3, 'target_count': 5},
    'case2': {'point_seed': 20261113, 'domain_seed': 12, 'target_count': 4},
    'case3': {'point_seed': 20261114, 'domain_seed': 20, 'target_count': 5},
    'case4': {'point_seed': 20261115, 'domain_seed': 32, 'target_count': 4, 'low_obstacle': True},
}[str(case_name)]
session = {
    'task': 'single_station_mobile_inspection_simulation',
    'case': str(case_name),
    'scene_generation': case,
    'map_directory': str(map_data.resolve()),
    'map_manifest_sha256': hashlib.sha256((map_data / 'manifest.json').read_bytes()).hexdigest(),
    'optimization_config': str(config.resolve()),
    'optimization_config_sha256': hashlib.sha256(config.read_bytes()).hexdigest(),
    'optimization': data,
    'git_revision': subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
}
output.write_text(json.dumps(session, ensure_ascii=False, indent=2) + '\n')
PY

set +e
bash scripts/inspection_sim/run_mobile_visual.sh "$case_name" "$output/$case_name" \
  "$map_data" "$ik_config" > "$output/run.log" 2>&1
task_result=$?
set -e
printf '%s\n' "$task_result" > "$output/task_exit_code"

set +e
python3 scripts/inspection_sim/score_mobile_cases.py "$output" "$case_name" \
  > "$output/score.json"
score_result=$?
set -e
printf '%s\n' "$score_result" > "$output/score_exit_code"

result="$score_result"
if (( task_result != 0 )); then result="$task_result"; fi
printf '%s\n' "$result" > "$output/exit_code"
echo "single-station exit=$result output=$output"
exit "$result"
