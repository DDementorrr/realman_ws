#!/usr/bin/env bash
# Dependency prefixes only. No workspace overlay and no process startup.
_realman_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash || return
if [[ "${REALMAN_ENV_PROFILE:-simulation}" != hardware ]]; then
  source "$_realman_root/.third_party/gz_ros2_control/install/local_setup.bash" || return
fi
for _realman_prefix in "$_realman_root/vendor/ros-deps/opt/ros/humble" "$_realman_root/sdk"; do
  export CMAKE_PREFIX_PATH="$_realman_prefix:${CMAKE_PREFIX_PATH:-}"
  export AMENT_PREFIX_PATH="$_realman_prefix:${AMENT_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$_realman_prefix/lib:${LD_LIBRARY_PATH:-}"
  export PYTHONPATH="$_realman_prefix/local/lib/python3.10/dist-packages:$_realman_prefix/lib/python3.10/site-packages:${PYTHONPATH:-}"
done
unset _realman_root _realman_prefix
