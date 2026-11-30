#!/usr/bin/env bash
# view starts feedback/display only; preview never creates a motion publisher.
set -eo pipefail
demo_hw="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$demo_hw/source_hardware_env.sh"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-43}" ROS_LOCALHOST_ONLY=1
# source_hardware_env defaults domain42; explicitly select the commissioning domain.
export ROS_DOMAIN_ID=43
demo_mode="${1:-help}"
if [[ $# -gt 0 ]]; then shift; fi
case "$demo_mode" in
  view)
    demo_stamp="$(date +%Y%m%d-%H%M%S)"
    demo_out="$demo_hw/records/joint-demo-view-$demo_stamp"
    mkdir -p "$demo_out"
    python3 "$demo_hw/scripts/sync_controller_model.py" --check
    demo_nodes="$(ros2 node list --no-daemon --spin-time 2)"
    demo_driver=true; demo_rsp=true; demo_camera=true; demo_raw=true; demo_aligned=true
    if [[ "$demo_nodes" == *$'/rm_driver'* ]]; then demo_driver=false; fi
    if [[ "$demo_nodes" == *$'/robot_state_publisher'* ]]; then demo_rsp=false; fi
    if [[ "$demo_nodes" == *$'/camera'* ]]; then demo_camera=false; fi
    if [[ "$demo_nodes" == *$'/raw_depth_colorizer'* ]]; then demo_raw=false; fi
    if [[ "$demo_nodes" == *$'/aligned_depth_colorizer'* ]]; then demo_aligned=false; fi
    # If reusing RSP, check d6 instead of silently showing a different model.
    if [[ "$demo_rsp" == false ]]; then
      python3 "$demo_hw/tools/joint_demo_check_description.py" "$demo_hw/src/realman_rm65/rm_description/config/controller_dh_20261111.json"
    fi
    export LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb
    echo "Display logs: $demo_out/view.log (no motion will be commanded)"
    ros2 launch "$demo_hw/tools/joint_demo_view.launch.py" \
      urdf:="$demo_hw/src/realman_rm65/rm_description/urdf/rm65b.urdf" \
      start_driver:="$demo_driver" start_rsp:="$demo_rsp" start_camera:="$demo_camera" \
      start_raw_colorizer:="$demo_raw" start_aligned_colorizer:="$demo_aligned" "$@" \
      2>&1 | tee "$demo_out/view.log"
    ;;
  preview) exec python3 "$demo_hw/tools/joint_demo.py" "$@" ;;
  run) exec python3 "$demo_hw/tools/joint_demo.py" --execute "$@" ;;
  stop) exec ros2 topic pub --once /rm_driver/move_stop_cmd std_msgs/msg/Empty '{}' ;;
  *)
    echo 'Usage: bash tools/joint_demo.sh view | preview --axes 1 | run --axes 1 --speed-percent 5 | stop'
    echo 'run requires per-axis GO; execute only from an onsite supervised terminal.'
    ;;
esac
