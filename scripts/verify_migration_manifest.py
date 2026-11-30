#!/usr/bin/env python3
"""Static checks for the deliberately small RM65B migration repository."""

from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
REQUIRED_PACKAGES = {
    "rm_driver",
    "rm_control",
    "rm_ros_interfaces",
    "rm_65_config",
    "inspection_pkg",
    "realsense2_camera",
    "realsense2_camera_msgs",
    "realsense2_description",
    "rm_description",
    "robot_realman_moveit_config",
    "robot_gazebo",
    "manipulation_bringup",
    "manipulation_moveit_adapter",
    "rm65b_operator_panel",
    "manipulation_demo",
    "rm65b_deployment_adapter",
}
BACKEND_INDEPENDENT_PACKAGES = {
    "inspection_pkg",
    "manipulation_moveit_adapter",
    "rm65b_operator_panel",
}
FORBIDDEN_BACKEND_DEPENDENCIES = {
    "gazebo",
    "robot_gazebo",
    "ros_gz_sim",
    "ros_gz_bridge",
    "gz_ros2_control",
}
FORBIDDEN_PATH_PARTS = {"manipulation_core", "franka_description", "moveit_resources"}
DEPENDENCY_TAGS = {
    "depend",
    "build_depend",
    "build_export_depend",
    "buildtool_depend",
    "exec_depend",
    "run_depend",
    "test_depend",
    "doc_depend",
}


def fail(message: str) -> None:
    print(f"FAIL {message}")
    raise SystemExit(1)


for package in sorted(REQUIRED_PACKAGES):
    package_roots = list((ROOT / "src").rglob("package.xml"))
    package_xml = next((p for p in package_roots if f"<name>{package}</name>" in p.read_text(encoding="utf-8")), None)
    if package_xml is None:
        fail(f"missing migrated package {package}")
    print(f"PASS migrated package {package}")

for package in sorted(BACKEND_INDEPENDENT_PACKAGES):
    candidates = [
        p
        for p in sorted((ROOT / "src").rglob("package.xml"))
        if p.parent.name == package
        and f"<name>{package}</name>" in p.read_text(encoding="utf-8")
    ]
    if not candidates:
        fail(f"missing reusable package {package}")
    package_xml = candidates[0]
    try:
        root = ET.parse(package_xml).getroot()
    except ET.ParseError as error:
        fail(f"cannot parse manifest {package_xml.relative_to(ROOT).as_posix()}: {error}")
    if (root.findtext("name") or "").strip() != package:
        fail(f"manifest {package_xml.relative_to(ROOT).as_posix()} does not declare package name {package}")
    declared = set()
    for element in root:
        if element.tag in DEPENDENCY_TAGS and element.text:
            declared.add(element.text.strip())
    forbidden = sorted(declared & FORBIDDEN_BACKEND_DEPENDENCIES)
    if forbidden:
        fail(
            f"reusable package {package} must stay simulation-independent but "
            f"{package_xml.relative_to(ROOT).as_posix()} depends on {', '.join(forbidden)}"
        )
    print(f"PASS reusable package {package} has no simulation-only dependencies")

for required in (
    "src/realman_rm65/robot_gazebo/urdf/rm65b_ctag2f120_gz.urdf.xacro",
    "src/realman_rm65/robot_gazebo/urdf/rm65b_gz.urdf.xacro",
    "src/realman_rm65/robot_gazebo/worlds/empty_mimic.sdf",
    "src/ros2_adapters/manipulation_bringup/launch/realman_moveit_gz.launch.py",
):
    if not (ROOT / required).is_file():
        fail(f"missing required migrated runtime asset {required}")
print("PASS RM65B gripper and bare-arm fallback runtime assets")

# 当前构建包保留RM65原模型和统一组合；完整厂商模型位于只读归档。
model = ROOT / "src/realman_rm65/rm_description"
if model.is_symlink() or not (model / 'urdf/rm65b.urdf').is_file():
    fail("rm_description必须是独立的持久化模型包")
subprocess.run([sys.executable, str(ROOT/'scripts/check_frozen_driver_packages.py')], check=True)
subprocess.run([sys.executable, str(ROOT/'scripts/sync_controller_model.py'), '--check'], check=True)
print("PASS 固定模型、驱动冻结和历史F110归档边界")

for path in (ROOT / "src").rglob("*"):
    if not path.is_file() or path.is_symlink():
        continue
    relative = path.relative_to(ROOT).as_posix()
    if any(part in relative for part in FORBIDDEN_PATH_PARTS):
        fail(f"official or educational excluded content leaked into migration: {relative}")
    text = path.read_text(encoding="utf-8", errors="ignore")
    for forbidden, label in (
        ("/opt/ros/jazzy", "Jazzy absolute path"),
        ("/home/ww/manipulation_ws", "source workspace absolute path"),
    ):
        if forbidden in text:
            fail(f"{label} found in {relative}")

print("PASS migrated source has no Jazzy/source-workspace references")
print("migration-manifest-check: PASS")
