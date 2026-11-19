#!/usr/bin/env bash
# Build only shared adapters; no simulator, driver, robot asset or bringup overlay.
set -eo pipefail
shared_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "${1:-}" != --clean-environment ]]; then
  exec env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 \
    bash --noprofile --norc "$0" --clean-environment
fi
source /opt/ros/humble/setup.bash
shared_mtc="$shared_root/.third_party/mtc/debroot/opt/ros/humble"
if [[ -d "$shared_mtc/share/moveit_task_constructor_core" ]]; then
  export AMENT_PREFIX_PATH="$shared_mtc:${AMENT_PREFIX_PATH:-}"
  export CMAKE_PREFIX_PATH="$shared_mtc:${CMAKE_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$shared_mtc/lib:${LD_LIBRARY_PATH:-}"
  export PYTHONPATH="$shared_mtc/local/lib/python3.10/dist-packages:$shared_mtc/lib/python3.10/site-packages:${PYTHONPATH:-}"
fi
export PYTHONNOUSERSITE=1 CMAKE_BUILD_PARALLEL_LEVEL=2
cd "$shared_root"
colcon --log-base log/shared_plugins build --parallel-workers 2 \
  --base-paths src/ros2_adapters/pick_place_perception src/ros2_adapters/pick_place_scene \
    src/ros2_adapters/pick_place_runtime src/ros2_adapters/pick_place_moveit \
    src/ros2_adapters/pick_place_mtc src/ros2_adapters/manipulation_moveit_adapter \
    src/ros2_adapters/rm65b_operator_panel \
  --build-base build/shared_plugins --install-base install/shared_plugins \
  --cmake-args -DPICK_PLACE_REQUIRE_MTC=ON -DBUILD_TESTING=OFF
