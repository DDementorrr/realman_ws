#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
image="${1:-realman-ws:humble-hardware}"
revision="$(git rev-parse HEAD)"
docker build --pull --file Dockerfile \
  --build-arg "REALMAN_GIT_SHA=$revision" \
  --tag "$image" .
printf 'Built hardware image %s for native architecture %s.\n' \
  "$image" "$(uname -m)"
printf 'Source Git commit %s\n' "$revision"
