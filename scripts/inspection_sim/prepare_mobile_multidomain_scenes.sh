#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

usage() {
  echo 'Usage: bash scripts/inspection_sim/prepare_mobile_multidomain_scenes.sh [EXPERIMENT_NAME [SEED_OFFSET]]' >&2
  exit 1
}
[[ $# -le 2 ]] || usage
experiment_name="${1:-mobile-scenes}"
seed_offset="${2:-100}"
[[ "$experiment_name" =~ ^[A-Za-z0-9][A-Za-z0-9._-]*$ ]] || usage
[[ "$seed_offset" =~ ^-?[0-9]+$ ]] || usage

mkdir -p records
output_base="records/${experiment_name}-scenes-$(date +%Y%m%d-%H%M)"
output="$output_base"
suffix=2
while ! mkdir "$output" 2>/dev/null; do
  [[ -e "$output" ]] || { echo "Cannot create output: $output" >&2; exit 1; }
  output="${output_base}-$(printf '%02d' "$suffix")"
  ((suffix+=1))
done

python3 - "$output/session.json" "$experiment_name" "$seed_offset" <<'PY'
import json
import subprocess
import sys
from pathlib import Path

path = Path(sys.argv[1])
session = {
    'task': 'prepare_multidomain_inspection_scenarios',
    'experiment_name': sys.argv[2],
    'seed_offset': int(sys.argv[3]),
    'git_revision': subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
}
path.write_text(json.dumps(session, ensure_ascii=False, indent=2) + '\n')
PY

python3 scripts/inspection_sim/prepare_multidomain_scenes.py \
  --output "$output/scenes" --seed-offset "$seed_offset" > "$output/generation.log" 2>&1
printf '%s\n' "$output/scenes"
