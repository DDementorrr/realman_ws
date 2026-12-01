#!/usr/bin/env bash
# Verify the targeted Humble MoveIt shutdown workaround without modifying ROS files.
set -eo pipefail
plugin=/opt/ros/humble/lib/libmoveit_simple_controller_manager.so
[[ -f "$plugin" ]] || { echo "MoveIt controller plugin not found: $plugin" >&2; exit 1; }
echo "For a shell session, source scripts/source_build_deps.sh."
echo "The two project launch files pass $plugin through LD_PRELOAD to move_group only."
