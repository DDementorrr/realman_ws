#!/usr/bin/env python3
"""检查硬件 Dockerfile 使用的源码闭包和模型基线。"""

from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
HARDWARE_PACKAGES = {
    "rm_ros_interfaces",
    "rm_control",
    "rm_driver",
    "rm_description",
    "robot_realman_moveit_config",
    "inspection_pkg",
    "realsense2_camera",
    "realsense2_camera_msgs",
    "realsense2_description",
    "rm65b_deployment_adapter",
    "rm65b_hardware_bringup",
}
FORBIDDEN_SIMULATION_DEPENDENCIES = {
    "gazebo",
    "robot_gazebo",
    "ros_gz_sim",
    "ros_gz_bridge",
    "gz_ros2_control",
}
DOCKER_INPUTS = (
    "src/realman_rm65/rm_ros_interfaces",
    "src/realman_rm65/rm_control",
    "src/realman_rm65/rm_driver",
    "src/realman_rm65/rm_description",
    "src/realman_rm65/robot_realman_moveit_config",
    "src/inspection_pkg",
    "src/realsense-ros/realsense2_camera",
    "src/realsense-ros/realsense2_camera_msgs",
    "src/realsense-ros/realsense2_description",
    "src/ros2_adapters/rm65b_deployment_adapter",
    "src/ros2_adapters/rm65b_hardware_bringup",
    "scripts/source_build_deps.sh",
    "tools/colorize_depth.py",
    "tools/commissioning_aruco.py",
    "source_hardware_env.sh",
    "vendor/sdk-offline.patch",
    "vendor/sdk-deps-versions.json",
)


def fail(message: str) -> None:
    print(f"FAIL {message}")
    raise SystemExit(1)


dockerfile = (ROOT / "Dockerfile").read_text(encoding="utf-8")
if "gz-harmonic" in dockerfile or "ros-humble-ros-gzharmonic" in dockerfile:
    fail("hardware Dockerfile must not install Gazebo")

for path in DOCKER_INPUTS:
    if not (ROOT / path).exists():
        fail(f"missing Docker build input {path}")
print("PASS hardware Docker inputs exist")

package_manifests = {}
for path in (ROOT / "src").rglob("package.xml"):
    try:
        package = ET.parse(path).getroot()
    except ET.ParseError as error:
        fail(f"cannot parse {path.relative_to(ROOT)}: {error}")
    package_manifests[(package.findtext("name") or "").strip()] = (path, package)

for name in sorted(HARDWARE_PACKAGES):
    if name not in package_manifests:
        fail(f"missing hardware package {name}")
    path, package = package_manifests[name]
    dependencies = {
        element.text.strip()
        for element in package
        if element.tag.endswith("_depend") and element.text
    }
    forbidden = sorted(dependencies & FORBIDDEN_SIMULATION_DEPENDENCIES)
    if forbidden:
        fail(f"{path.relative_to(ROOT)} depends on simulation package(s): {', '.join(forbidden)}")
    print(f"PASS hardware package {name}")

model = ROOT / "src/realman_rm65/rm_description"
if model.is_symlink() or not (model / "urdf/rm65b.urdf").is_file():
    fail("rm_description must be a standalone persistent model package")
subprocess.run([sys.executable, str(ROOT / "scripts/check_frozen_driver_packages.py")], check=True)
subprocess.run([sys.executable, str(ROOT / "scripts/sync_controller_model.py"), "--check"], check=True)
print("PASS fixed model and frozen driver baseline")

print("hardware-build-manifest-check: PASS")
