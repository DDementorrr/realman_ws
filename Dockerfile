# 实机专用 ROS 2 Humble 环境。只在目标设备架构上构建，不包含 Gazebo。
FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive ROS_DISTRO=humble REALMAN_ENV_PROFILE=hardware
ARG REALMAN_GIT_SHA=unknown
ENV REALMAN_GIT_SHA=${REALMAN_GIT_SHA}
LABEL org.opencontainers.image.revision=${REALMAN_GIT_SHA}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
WORKDIR /root/realman_ws

RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates curl git python3-rosdep \
      python3-colcon-common-extensions python3-venv python3-opencv python3-numpy \
      python3-scipy python3-yaml python3-pip \
      build-essential cmake ninja-build pkg-config libusb-1.0-0-dev libfcl-dev \
      iproute2 usbutils \
      ros-humble-moveit \
      ros-humble-robot-state-publisher ros-humble-tf2-ros ros-humble-xacro \
    && (rosdep init || test -f /etc/ros/rosdep/sources.list.d/20-default.list)

COPY src/realman_rm65/rm_ros_interfaces/ src/realman_rm65/rm_ros_interfaces/
COPY src/realman_rm65/rm_control/ src/realman_rm65/rm_control/
COPY src/realman_rm65/rm_driver/ src/realman_rm65/rm_driver/
COPY src/realman_rm65/rm_description/ src/realman_rm65/rm_description/
COPY src/realman_rm65/robot_realman_moveit_config/ src/realman_rm65/robot_realman_moveit_config/
COPY src/inspection_core/ src/inspection_core/
COPY src/inspection_pkg/ src/inspection_pkg/
COPY src/realsense-ros/realsense2_camera/ src/realsense-ros/realsense2_camera/
COPY src/realsense-ros/realsense2_camera_msgs/ src/realsense-ros/realsense2_camera_msgs/
COPY src/realsense-ros/realsense2_description/ src/realsense-ros/realsense2_description/
COPY src/ros2_adapters/rm65b_hardware_bringup/ src/ros2_adapters/rm65b_hardware_bringup/
# 实机和仿真读取同一份规划默认值，现场设备参数仍由运行时挂载。
COPY config/planning/ config/planning/
COPY scripts/source_build_deps.sh scripts/source_build_deps.sh
COPY tools/colorize_depth.py tools/commissioning_aruco.py tools/
COPY source_hardware_env.sh ./

# 使用锁定版本构建 RealSense SDK，支持目标机 USB 相机。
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
    && rosdep update \
    && rosdep install --from-paths src --ignore-src --skip-keys="librealsense2" -y \
    && cmake -S vendor/librealsense -B build/sdk -G Ninja \
         -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/root/realman_ws/sdk \
         -DREALMAN_SDK_DEPS=/root/realman_ws/vendor/sdk-deps -DFORCE_RSUSB_BACKEND=ON \
         -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF -DBUILD_UNIT_TESTS=OFF -DBUILD_PYTHON_BINDINGS=OFF \
    && cmake --build build/sdk --parallel 2 \
    && cmake --install build/sdk \
    && source /opt/ros/humble/setup.bash \
    && source scripts/source_build_deps.sh \
    && colcon build --symlink-install --base-paths src \
         --packages-select rm_ros_interfaces rm_control rm_driver rm_description \
           robot_realman_moveit_config inspection_core inspection_pkg realsense2_camera_msgs \
           realsense2_description realsense2_camera rm65b_hardware_bringup \
           --parallel-workers 2 \
         --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && source install/local_setup.bash \
    && .venv-reachability/bin/python -c "import cv2, fcl; from rm_ros_interfaces.msg import Movej; from inspection_pkg import targets; assert hasattr(cv2, 'aruco')" \
    && apt-get clean

ENV REALMAN_WORKSPACE=/root/realman_ws
CMD ["bash"]
