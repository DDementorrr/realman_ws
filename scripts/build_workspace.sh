#!/usr/bin/env bash
# Rebuild the unified workspace without a previously sourced workspace chain.
set -eo pipefail
if [[ "${REALMAN_CLEAN_BUILD_ENV:-}" != 1 ]]; then
  exec env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 REALMAN_CLEAN_BUILD_ENV=1 \
    bash --noprofile --norc "$0" "$@"
fi
realman_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$realman_root"
export CMAKE_BUILD_PARALLEL_LEVEL=2 PYTHONNOUSERSITE=1
python3 scripts/check_frozen_driver_packages.py
python3 scripts/sync_controller_model.py --check
mkdir -p records/workspace-merge-20261112
cmake -S vendor/librealsense -B build/sdk -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$realman_root/sdk" \
  -DREALMAN_SDK_DEPS="$realman_root/vendor/sdk-deps" -DFORCE_RSUSB_BACKEND=ON -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF \
  -DBUILD_UNIT_TESTS=OFF -DBUILD_PYTHON_BINDINGS=OFF
cmake --build build/sdk -j 2
cmake --install build/sdk
if [[ "${1:-}" == --sdk-only ]]; then exit 0; fi
source scripts/source_build_deps.sh
python3 scripts/sync_controller_model.py --check
colcon build --symlink-install --base-paths src --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/local_setup.bash
# Compilation never opens a device.
cmake -S tools/acceptance_panel -B build/acceptance_panel
cmake --build build/acceptance_panel -j 2
for probe in probe_rm65_readonly probe_rm65_dh probe_rm65_udp_callback; do
  g++ -std=c++17 "tools/$probe.cpp" -I src/realman_rm65/rm_driver/include/rm_driver \
    -L src/realman_rm65/rm_driver/lib -lapi_cpp -pthread \
    '-Wl,-rpath,$ORIGIN/../src/realman_rm65/rm_driver/lib' -o "tools/$probe"
done
for probe in probe_d435_sdk probe_realsense_sdk; do
  g++ -std=c++17 "tools/$probe.cpp" -I sdk/include -L sdk/lib -lrealsense2 \
    '-Wl,-rpath,$ORIGIN/../sdk/lib' -o "tools/$probe"
done
bash tools/verify_offline.sh
