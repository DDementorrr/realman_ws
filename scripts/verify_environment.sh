#!/usr/bin/env bash
set -o pipefail
workspace_root="${REALMAN_WS_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
source /opt/ros/humble/setup.bash 2>/dev/null || { echo "FAIL: /opt/ros/humble/setup.bash missing"; exit 1; }
third_party_setup="$workspace_root/.third_party/gz_ros2_control/install/setup.bash"
if [[ -f "$third_party_setup" ]]; then source "$third_party_setup"; fi
workspace_setup="$workspace_root/install/setup.bash"
if [[ -f "$workspace_setup" ]]; then
  source "$workspace_setup"
else
  echo "WARN workspace is not built: $workspace_setup"
fi
checks=(ros2 colcon cmake gz rviz2)
failed=0
for c in "${checks[@]}"; do
  if command -v "$c" >/dev/null 2>&1; then printf 'PASS %-8s %s\n' "$c" "$(command -v "$c")"; else printf 'FAIL %-8s missing\n' "$c"; failed=1; fi
done
if command -v gz >/dev/null 2>&1 && gz sim --versions 2>/dev/null | grep -Eq '(^|[[:space:]])8(\.|$)'; then
  echo "PASS Gazebo Harmonic (gz-sim 8)"
else
  echo "FAIL Gazebo Harmonic (gz-sim 8) not detected"
  failed=1
fi
for p in moveit_ros_planning ros_gz_sim ros_gz_bridge gz_ros2_control tf2_tools controller_manager joint_trajectory_controller; do
  if ros2 pkg prefix "$p" >/dev/null 2>&1; then echo "PASS package $p"; else echo "FAIL package $p"; failed=1; fi
done
for p in rm65b_operator_panel manipulation_moveit_adapter manipulation_bringup manipulation_demo changingtek_gripper_driver robot_gazebo robot_realman_moveit_config robot_changingtek_description rm_description; do
  if ros2 pkg prefix "$p" >/dev/null 2>&1; then echo "PASS workspace package $p"; else echo "FAIL workspace package $p"; failed=1; fi
done
mtc_executable="$workspace_root/install/pick_place_mtc/lib/pick_place_mtc/plan_pick_place"
if [[ -x "$mtc_executable" ]]; then
  mtc_missing=$(ldd "$mtc_executable" 2>&1 | grep 'not found' || true)
  if [[ -z "$mtc_missing" ]]; then
    echo "PASS MTC runtime shared libraries"
  else
    echo "FAIL MTC runtime shared libraries: $mtc_missing"
    failed=1
  fi
  if python3 -c 'from moveit_task_constructor_msgs.msg import Solution; from moveit_task_constructor_msgs.action import ExecuteTaskSolution; from pick_place_moveit import RosActionBackend' 2>/dev/null; then
    echo "PASS MTC messages and execution backend Python imports"
  else
    echo "FAIL MTC messages or execution backend Python imports; reload the workspace environment"
    failed=1
  fi
fi
timeout 10s ros2 doctor --report >/tmp/manipulation_ros2_doctor.txt 2>&1 || true
echo "doctor report: /tmp/manipulation_ros2_doctor.txt"
exit "$failed"
