#!/usr/bin/env bash
# Environment only; simulated device topics remain in the simulation domain.
if [[ "${REALMAN_ENV_PROFILE:-simulation}" != simulation ]]; then
  echo '已加载实机环境；请在新终端加载仿真环境。' >&2
  return 1
fi
if [[ "${ROS_DOMAIN_ID:-86}" == 42 || "${ROS_DOMAIN_ID:-86}" == 43 ]]; then
  echo '实机域 42/43 不用于仿真；请在新终端选择仿真域。' >&2
  return 1
fi
_sim_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$_sim_ws/scripts/source_build_deps.sh" || return
source "$_sim_ws/install/local_setup.bash" || return
export REALMAN_ENV_PROFILE=simulation RM65B_INTERFACE_PROFILE=simulation
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-86}"
export GZ_PARTITION="${GZ_PARTITION:-realman_sim_${ROS_DOMAIN_ID}}"
unset _sim_ws
