#!/usr/bin/env bash
set -eo pipefail
hardware_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$hardware_ws/source_hardware_env.sh"
for package in rm_driver rm_control rm_ros_interfaces rm_description rm_65_config inspection_pkg realsense2_camera realsense2_camera_msgs realsense2_description diagnostic_updater; do
  ros2 pkg prefix "$package"
done
for library in "$hardware_ws/install/rm_driver/lib/rm_driver/rm_driver" "$hardware_ws/install/realsense2_camera/lib/librealsense2_camera.so" "$hardware_ws/install/realsense2_camera/lib/realsense2_camera/realsense2_camera_node"; do
  dependencies=$(ldd "$library")
  if [[ "$dependencies" == *'not found'* ]]; then echo "$dependencies"; exit 1; fi
  echo "PASS dynamic dependencies: $library"
done
HARDWARE_WS="$hardware_ws" python3 - <<'PY'
import ctypes, os
from pathlib import Path
from rm_ros_interfaces.msg import Movej
from realsense2_camera_msgs.msg import RGBD
import cv2
root=Path(os.environ['HARDWARE_WS'])
api=ctypes.CDLL(str(root/'sdk/lib/librealsense2.so'))
api.rs2_get_api_version.argtypes=[ctypes.POINTER(ctypes.c_void_p)]
api.rs2_get_api_version.restype=ctypes.c_int
err=ctypes.c_void_p()
version=api.rs2_get_api_version(ctypes.byref(err))
assert not err.value and version==25803, (version,err.value)
assert hasattr(cv2,'aruco'), 'ArUco missing'
assert 'FORCE_RSUSB_BACKEND:BOOL=ON' in (root/'build/sdk/CMakeCache.txt').read_text()
print('PASS SDK API 2.58.3, RSUSB, ROS messages, OpenCV ArUco; no device enumeration or connection')
PY
