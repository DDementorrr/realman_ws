#!/usr/bin/env bash
# Sample only. Indexing/evaluation are separate steps after the dataset is reviewed.
set -euo pipefail
task_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
task_config="${1:-${task_root}/scripts/reachability/config/offline.json}"
task_out="${2:-${task_root}/data/reachability/rm65-controller-d455-f120-20261115}"
task_python="${task_root}/.venv-reachability/bin/python"
if [[ ! -x "${task_python}" ]]; then
  echo "Missing ${task_python}; follow scripts/reachability/README.md setup." >&2
  exit 1
fi
task_extra=()
if [[ $# -ge 3 ]]; then task_extra=(--samples "$3"); fi
exec "${task_python}" "${task_root}/scripts/reachability/run.py" \
  --config "${task_config}" --out "${task_out}" sample "${task_extra[@]}"
