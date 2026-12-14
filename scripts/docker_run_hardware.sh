#!/usr/bin/env bash
set -euo pipefail
if [[ $# -lt 2 || $# -gt 4 ]]; then
  echo "Usage: $0 SITE_FEEDBACK.yaml CAMERA_PARAMS.yaml [IMAGE] [REACHABILITY_MAP_DIR]" >&2
  exit 2
fi
site_config="$(realpath "$1")"
camera_config="$(realpath "$2")"
[[ -f "$site_config" ]] || { echo "Missing site config: $site_config" >&2; exit 2; }
[[ -f "$camera_config" ]] || { echo "Missing camera config: $camera_config" >&2; exit 2; }
[[ -d /dev/bus/usb ]] || { echo 'Host has no /dev/bus/usb; expose the camera to the Docker host first.' >&2; exit 1; }
image="${3:-realman-ws:humble-hardware}"
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
map_data="$(realpath "${4:-$workspace/data/reachability/mobile-rm65-1p5m-20261120}")"
[[ -f "$map_data/manifest.json" && -f "$map_data/rm4d.npz" && -f "$map_data/SHA256SUMS" ]] || {
  echo "Missing controller reachability map or checksums: $map_data" >&2
  exit 2
}
(cd "$map_data" && sha256sum --quiet --check SHA256SUMS) || {
  echo "Reachability map checksum validation failed: $map_data" >&2
  exit 2
}
cd "$(dirname "${BASH_SOURCE[0]}")/.."
mkdir -p records
exec docker run --rm --init -it --network host --ipc host \
  --env REALMAN_ENV_PROFILE=hardware --env ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" \
  --env REALMAN_SITE_DRIVER_PARAMS=/run/realman/site-feedback.yaml \
  --env REALMAN_SITE_CAMERA_PARAMS=/run/realman/camera.yaml \
  --env REALMAN_REACHABILITY_MAP=/run/realman/reachability-map \
  --device-cgroup-rule 'c 189:* rwm' \
  --volume /dev/bus/usb:/dev/bus/usb \
  --volume /run/udev:/run/udev:ro \
  --mount "type=bind,source=$PWD/records,target=/root/realman_ws/records" \
  --mount "type=bind,source=$map_data,target=/run/realman/reachability-map,readonly" \
  --mount "type=bind,source=$site_config,target=/run/realman/site-feedback.yaml,readonly" \
  --mount "type=bind,source=$camera_config,target=/run/realman/camera.yaml,readonly" \
  "$image" bash -c 'source source_hardware_env.sh || exit; echo "Hardware profile loaded. No driver or motion has been started."; exec bash'
