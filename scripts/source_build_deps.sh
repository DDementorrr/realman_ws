#!/usr/bin/env bash
# Dependency prefixes only. No workspace overlay and no process startup.
_realman_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash || return
if [[ "${REALMAN_ENV_PROFILE:-simulation}" != hardware ]]; then
  _gz_control_setup="$_realman_root/.third_party/gz_ros2_control/install/local_setup.bash"
  if [[ -f "$_gz_control_setup" ]]; then
    source "$_gz_control_setup" || return
  fi
fi
for _realman_prefix in "$_realman_root/vendor/ros-deps/opt/ros/humble" "$_realman_root/sdk"; do
  export CMAKE_PREFIX_PATH="$_realman_prefix:${CMAKE_PREFIX_PATH:-}"
  export AMENT_PREFIX_PATH="$_realman_prefix:${AMENT_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$_realman_prefix/lib:${LD_LIBRARY_PATH:-}"
  export PYTHONPATH="$_realman_prefix/local/lib/python3.10/dist-packages:$_realman_prefix/lib/python3.10/site-packages:${PYTHONPATH:-}"
done
# Keep MoveIt's controller-manager plugin mapped until move_group exits.
# Humble 2.5.10 otherwise unloads its shared library while callback-group
# destruction is still unwinding. The launch files apply this only to move_group.
unset REALMAN_MOVEIT_PLUGIN_PRELOAD
_realman_moveit_plugin=/opt/ros/humble/lib/libmoveit_simple_controller_manager.so
if [[ -f "$_realman_moveit_plugin" ]]; then
  export REALMAN_MOVEIT_PLUGIN_PRELOAD="$_realman_moveit_plugin"
fi
unset _realman_root _realman_prefix _realman_moveit_plugin _gz_control_setup
