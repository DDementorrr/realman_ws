#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
image="${1:-realman-ws:humble-harmonic}"
docker build --pull --tag "$image" .
printf 'Built %s for native architecture %s. Run it with scripts/docker_run.sh %s\n' \
  "$image" "$(uname -m)" "$image"
