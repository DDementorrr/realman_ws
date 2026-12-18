#!/usr/bin/env python3
"""离线检查配置格式、硬件 Docker 源码清单和模型基线，不连接设备。"""

import argparse
import ast
import json
import math
from pathlib import Path
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import yaml


ROOT = Path(__file__).resolve().parents[1]
HARDWARE_PACKAGES = {
    "inspection_core",
    "rm_ros_interfaces",
    "rm_control",
    "rm_driver",
    "rm_description",
    "robot_realman_moveit_config",
    "inspection_pkg",
    "realsense2_camera",
    "realsense2_camera_msgs",
    "realsense2_description",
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
    "src/inspection_core",
    "src/inspection_pkg",
    "src/realsense-ros/realsense2_camera",
    "src/realsense-ros/realsense2_camera_msgs",
    "src/realsense-ros/realsense2_description",
    "src/ros2_adapters/rm65b_hardware_bringup",
    "config/planning/inspection_planning.json",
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


def unique_json_object(pairs):
    """拒绝重复键，避免文件看起来已修改但解析时被后一个值覆盖。"""
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate key {key}")
        result[key] = value
    return result


def reject_json_constant(value):
    raise ValueError(f"non-finite JSON number {value}")


def validate_planning_config(data, *, mobile=False):
    """检查已迁移配置的基础结构，不将参数合法性等同于运动安全。"""
    if not isinstance(data, dict):
        raise ValueError("expected a JSON object")
    if mobile:
        for key in ("seed_pool", "roll_prefilter", "cross_roll_selection"):
            if not isinstance(data.get(key), dict):
                raise ValueError(f"{key} must be an object")
            if type(data[key].get("enabled")) is not bool:
                raise ValueError(f"{key}.enabled must be boolean")
        if data.get("roll_select_mode") not in ("full", "pruned"):
            raise ValueError("roll_select_mode must be full or pruned")
        for key in ("roll_top_k", "max_ik_per_roll", "max_solutions_per_roll"):
            if type(data.get(key)) is not int or data[key] < 1:
                raise ValueError(f"{key} must be a positive integer")
    else:
        if not isinstance(data.get("planner_id"), str) or not data["planner_id"].strip():
            raise ValueError("planner_id must be a nonempty string")
        planning_time = data.get("planning_time_s")
        if (type(planning_time) not in (int, float) or not math.isfinite(planning_time)
                or planning_time <= 0):
            raise ValueError("planning_time_s must be positive and finite")


def check_configs():
    """只读取 Git 清单内的配置和本轮新目录，避开忽略的现场文件。"""
    tracked = subprocess.check_output(
        ["git", "ls-files", "-z", "config"], cwd=ROOT
    ).decode().split("\0")
    paths = {ROOT / name for name in tracked if name}
    for directory in ("config/planning", "config/experiments/simulation", "config/templates",
                      "config/baseline", "config/reachability", "config/visualization",
                      "config/profiles/hardware"):
        paths.update((ROOT / directory).glob("*"))
    # 仿真专用参数由运行入口校验，清单另外检查重复键与非法 JSON。
    try:
        from inspection_sim.simulation_profile import PROFILE_PATH
    except (KeyError, TypeError, OSError, ValueError, OverflowError):
        fail("invalid simulation profile config/profiles/simulation/inspection.json")
    paths.add(PROFILE_PATH)
    count = 0
    for path in sorted(paths):
        try:
            if path.is_symlink() and not path.resolve().is_relative_to(ROOT / "config"):
                raise ValueError("compatibility link leaves config directory")
            if path.suffix == ".json":
                data = json.loads(path.read_text(), object_pairs_hook=unique_json_object,
                                  parse_constant=reject_json_constant)
                if path.name == "inspection_planning.json":
                    validate_planning_config(data)
                elif path.name.startswith("mobile_"):
                    validate_planning_config(data, mobile=True)
            elif path.suffix in (".yaml", ".rviz"):
                yaml.safe_load(path.read_text())
            else:
                continue
        except (OSError, ValueError, yaml.YAMLError):
            # 不回显解析器异常，避免把现场配置的原始内容打印到日志。
            fail(f"invalid config format or required structure {path.relative_to(ROOT)}")
        count += 1
    hardware_directory = ROOT / "config/profiles/hardware"
    ipv4_pattern = re.compile(r"(?<![\d.])(?:\d{1,3}\.){3}\d{1,3}(?![\d.])")
    for path in sorted(hardware_directory.glob("*.yaml")):
        text = path.read_text(encoding="utf-8")
        config = yaml.safe_load(text) or {}
        if ipv4_pattern.search(text):
            fail(f"hardware template contains a literal IPv4 address {path.relative_to(ROOT)}")
        driver = (config.get("rm_driver") or {}).get("ros__parameters", {})
        for key in ("arm_ip", "udp_ip"):
            value = driver.get(key)
            if value and not str(value).startswith("REPLACE_WITH_"):
                fail(f"hardware template {key} must be supplied by the target host: {path.relative_to(ROOT)}")
        camera = config.get("/camera", config.get("camera", {}))
        serial = (camera.get("ros__parameters") or {}).get("serial_no")
        if serial and not str(serial).startswith("REPLACE_WITH_"):
            fail(f"hardware template contains a camera serial number {path.relative_to(ROOT)}")
    print(f"PASS {count} tracked or migrated config paths parse; planning structures valid")
    print("PASS hardware YAML contains no literal IPv4 addresses or camera serial numbers")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--configs-only", action="store_true",
                        help="only parse tracked configs and check migrated planning structures")
    args = parser.parse_args()
    check_configs()
    if args.configs_only:
        return
    check_hardware_manifest()


def check_core_imports():
    """核心的外部 Python 依赖与 inspection_core/package.xml 一致。"""
    directory = ROOT / "src/inspection_core/inspection_core"
    modules = sorted(directory.rglob("*.py"))
    if not (directory / "__init__.py").is_file():
        fail("missing inspection_core package")
    allowed = sys.stdlib_module_names | {"inspection_core", "numpy", "scipy"}
    for path in modules:
        try:
            tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        except SyntaxError as error:
            fail(f"cannot parse core module {path.relative_to(ROOT)}: {error}")
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imported = {alias.name.split(".", 1)[0] for alias in node.names}
            elif isinstance(node, ast.ImportFrom) and not node.level and node.module:
                imported = {node.module.split(".", 1)[0]}
            else:
                continue
            unexpected = sorted(imported - allowed)
            if unexpected:
                fail(f"{path.relative_to(ROOT)}:{node.lineno} unexpected core imports {unexpected}")
    print(f"PASS inspection_core static imports ({len(modules)} modules)")


def check_hardware_manifest():
    dockerfile = (ROOT / "Dockerfile").read_text(encoding="utf-8")
    if "gz-harmonic" in dockerfile or "ros-humble-ros-gzharmonic" in dockerfile:
        fail("hardware Dockerfile must not install Gazebo")
    if "COPY config/planning/ config/planning/" not in dockerfile:
        fail("hardware Dockerfile must include shared planning defaults")
    if "COPY src/inspection_core/ src/inspection_core/" not in dockerfile:
        fail("hardware Dockerfile must include the shared inspection core")
    if "inspection_core" not in dockerfile:
        fail("hardware package selection must include inspection_core")
    if "COPY config/profiles/simulation" in dockerfile:
        fail("hardware image must not copy simulation profiles")
    if "COPY config/profiles/hardware" in dockerfile:
        fail("hardware image must receive site parameters from read-only runtime mounts")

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
            if (element.tag == "depend" or element.tag.endswith("_depend")) and element.text
        }
        forbidden = sorted(dependencies & FORBIDDEN_SIMULATION_DEPENDENCIES)
        if forbidden:
            fail(f"{path.relative_to(ROOT)} depends on simulation package(s): {', '.join(forbidden)}")
        print(f"PASS hardware package {name}")

    check_core_imports()

    model = ROOT / "src/realman_rm65/rm_description"
    if model.is_symlink() or not (model / "urdf/rm65b.urdf").is_file():
        fail("rm_description must be a standalone persistent model package")
    subprocess.run([sys.executable, str(ROOT / "scripts/check_frozen_driver_packages.py")], check=True)
    subprocess.run([sys.executable, str(ROOT / "scripts/sync_controller_model.py"), "--check"], check=True)
    print("PASS fixed model and frozen driver baseline")

    print("hardware-build-manifest-check: PASS")


if __name__ == "__main__":
    main()
