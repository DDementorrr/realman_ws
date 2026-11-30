#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
image="${1:-realman-ws:humble-harmonic}"
if (($#)); then shift; fi
map_data="$PWD/data/reachability/mobile-rm65-20261118"
mounts=()
if [[ -d "$map_data" ]]; then
  mounts+=(--mount "type=bind,source=$map_data,target=/root/realman_ws/data/reachability/mobile-rm65-20261118,readonly")
fi
mkdir -p records
terminal=()
if [[ -t 0 && -t 1 ]]; then terminal=(-it); fi
exec docker run --rm --init "${terminal[@]}" --network host --ipc host \
  --env ROS_DOMAIN_ID=86 --env ROS_LOCALHOST_ONLY=1 \
  --env GZ_PARTITION="${GZ_PARTITION:-realman_docker_$$}" \
  --mount "type=bind,source=$PWD/records,target=/root/realman_ws/records" \
  "${mounts[@]}" "$image" \
  bash -c 'source scripts/source_sim_env.sh || exit; if (($#)); then exec "$@"; fi; exec bash' bash "$@"
