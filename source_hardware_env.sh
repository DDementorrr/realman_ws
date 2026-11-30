#!/usr/bin/env bash
# Source in a fresh terminal. Environment only; does not start devices.
if [[ "${REALMAN_ENV_PROFILE:-hardware}" != hardware ]]; then
  echo '已加载仿真环境；请在新终端加载实机环境。' >&2
  return 1
fi
if [[ "${ROS_DOMAIN_ID:-42}" == 86 ]]; then
  echo 'ROS_DOMAIN_ID=86 保留给仿真；实机请显式选择 42 或现场域。' >&2
  return 1
fi
_hardware_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REALMAN_ENV_PROFILE=hardware source "$_hardware_ws/scripts/source_build_deps.sh" || return
source "$_hardware_ws/install/local_setup.bash" || return
export REALMAN_ENV_PROFILE=hardware RM65B_INTERFACE_PROFILE=deployed
export RM65B_DEPLOYED_TIP=Link6 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
unset _hardware_ws
