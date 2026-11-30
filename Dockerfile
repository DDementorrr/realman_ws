# Native-architecture ROS 2 Humble + Gazebo Harmonic image for realman_ws.
# Build on the destination architecture (linux/amd64 or linux/arm64).
FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive ROS_DISTRO=humble GZ_VERSION=harmonic REALMAN_ENV_PROFILE=simulation
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
WORKDIR /root/realman_ws

RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates curl gnupg lsb-release git python3-rosdep python3-vcstool \
      python3-colcon-common-extensions python3-venv python3-opencv python3-numpy python3-scipy \
      python3-yaml python3-pil python3-matplotlib python3-pip \
      build-essential cmake ninja-build pkg-config libusb-1.0-0-dev libfcl-dev \
      libgl1-mesa-dri mesa-utils iproute2 usbutils \
      ros-humble-desktop ros-humble-moveit \
      ros-humble-robot-state-publisher ros-humble-tf2-ros ros-humble-xacro \
    && mkdir -p /usr/share/keyrings \
    && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update && apt-get install -y --no-install-recommends gz-harmonic \
    && (rosdep init || test -f /etc/ros/rosdep/sources.list.d/20-default.list)

COPY src/ src/
COPY scripts/ scripts/
COPY tools/ tools/
COPY config/ config/
COPY source_hardware_env.sh ./

# OSRF ships the Humble/Harmonic bridge for amd64. Build the same version
# from source alongside gz_ros2_control on arm64.
RUN rosdep update \
    && case "$(dpkg --print-architecture)" in \
      amd64) apt-get install -y --no-install-recommends ros-humble-ros-gzharmonic ;; \
      arm64) git clone --depth 1 --branch 0.244.12 https://github.com/gazebosim/ros_gz.git /tmp/ros_gz \
        && mkdir -p .third_party/gz_ros2_control/src \
        && mv /tmp/ros_gz/{ros_gz_bridge,ros_gz_interfaces,ros_gz_sim} .third_party/gz_ros2_control/src/ ;; \
      *) echo "Unsupported architecture: $(dpkg --print-architecture)" >&2; exit 1 ;; \
    esac \
    && bash scripts/build_gz_ros2_control_harmonic.sh

# A fresh checkout does not contain the host's ignored SDK directory.
ARG LIBREALSENSE_COMMIT=dfd6aa91250f5c31521d72d627865417989bb4e7
COPY vendor/sdk-offline.patch vendor/sdk-deps-versions.json vendor/
RUN git init vendor/librealsense \
    && git -C vendor/librealsense fetch --depth 1 https://github.com/realsenseai/librealsense.git "$LIBREALSENSE_COMMIT" \
    && git -C vendor/librealsense checkout --detach FETCH_HEAD \
    && git -C vendor/librealsense apply vendor/sdk-offline.patch \
    && python3 - <<'PYSDK'
import hashlib, json, pathlib, subprocess, urllib.request
versions = json.loads(pathlib.Path('vendor/sdk-deps-versions.json').read_text())
root = pathlib.Path('vendor/sdk-deps')
root.mkdir(parents=True, exist_ok=True)
repositories = {
    'json': ('https://github.com/nlohmann/json.git', versions[0]['commit']),
    'fastcdr': ('https://github.com/eProsima/Fast-CDR.git', versions[1]['commit']),
    'yaml_cpp': ('https://github.com/jbeder/yaml-cpp.git', versions[2]['commit']),
}
for name, (url, commit) in repositories.items():
    subprocess.run(['git', 'init', str(root / name)], check=True, stdout=subprocess.DEVNULL)
    subprocess.run(['git', '-C', str(root / name), 'fetch', '--depth', '1', url, commit], check=True)
    subprocess.run(['git', '-C', str(root / name), 'checkout', '--detach', 'FETCH_HEAD'], check=True)
sqlite = versions[3]
archive = urllib.request.urlopen('https://sqlite.org/2025/sqlite-amalgamation-3490100.zip', timeout=60).read()
if hashlib.sha256(archive).hexdigest() != sqlite['sqlite3_c_sha256']:
    raise SystemExit('SQLite amalgamation SHA-256 mismatch')
import io, zipfile
with zipfile.ZipFile(io.BytesIO(archive)) as bundle:
    entry = next(name for name in bundle.namelist() if name.endswith('/sqlite3.c'))
    (root / 'sqlite3' / 'sqlite3.c').parent.mkdir(parents=True, exist_ok=True)
    (root / 'sqlite3' / 'sqlite3.c').write_bytes(bundle.read(entry))
PYSDK

RUN case "$(dpkg --print-architecture)" in \
      arm64) cp src/realman_rm65/rm_driver/lib/linux_arm64_c++_v1.1.5/libapi_cpp.so src/realman_rm65/rm_driver/lib/libapi_cpp.so ;; \
      amd64) cp src/realman_rm65/rm_driver/lib/linux_x86_c++_v1.1.5/libapi_cpp.so src/realman_rm65/rm_driver/lib/libapi_cpp.so ;; \
      *) echo "Unsupported architecture: $(dpkg --print-architecture)" >&2; exit 1 ;; \
    esac \
    && python3 -m venv --system-site-packages .venv-reachability \
    && .venv-reachability/bin/python -m pip install --no-cache-dir python-fcl==0.7.0.11 \
    && rosdep install --from-paths src --ignore-src \
         --skip-keys="librealsense2 ros_gz_bridge ros_gz_sim gz_ros2_control" -y \
    && cmake -S vendor/librealsense -B build/sdk -G Ninja \
         -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/root/realman_ws/sdk \
         -DREALMAN_SDK_DEPS=/root/realman_ws/vendor/sdk-deps -DFORCE_RSUSB_BACKEND=ON \
         -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF -DBUILD_UNIT_TESTS=OFF -DBUILD_PYTHON_BINDINGS=OFF \
    && cmake --build build/sdk --parallel 2 \
    && cmake --install build/sdk \
    && source /opt/ros/humble/setup.bash \
    && source scripts/source_build_deps.sh \
    && colcon build --symlink-install --base-paths src --parallel-workers 2 \
         --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && source install/local_setup.bash \
    && cmake -S tools/acceptance_panel -B build/acceptance_panel \
    && cmake --build build/acceptance_panel --parallel 2 \
    && ldd "$(ros2 pkg prefix gz_ros2_control)/lib/libgz_ros2_control-system.so" | grep 'libgz-sim8.so' \
    && ros2 pkg prefix ros_gz_bridge \
    && .venv-reachability/bin/python -c "import cv2, fcl; from rm_ros_interfaces.msg import Movej; from inspection_pkg import targets; assert hasattr(cv2, 'aruco')" \
    && apt-get clean

ENV REALMAN_WORKSPACE=/root/realman_ws
CMD ["bash"]
