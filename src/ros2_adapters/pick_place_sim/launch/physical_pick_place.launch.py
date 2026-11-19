"""Stage 4: execute the same MTC task using contact alone, without a fixed joint."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory("pick_place_sim")) / "launch" / "plan_pick_place_sim.launch.py")
        ),
        launch_arguments={
            **{name: LaunchConfiguration(name) for name in ('publish_table', 'environment_ready_topic', 'candidate_config', 'candidate_archive', 'candidate_binding_files', 'planning_candidates', 'wrist_camera_sensor')},
            "target_capture_service": LaunchConfiguration("target_capture_service"),
            "headless": LaunchConfiguration("headless"),
            "use_rviz": LaunchConfiguration("use_rviz"),
            "pick_place_attachment": LaunchConfiguration("pick_place_attachment"),
            "physical_grasp": LaunchConfiguration("physical_grasp"),
            "wrist_camera": LaunchConfiguration("wrist_camera"),
            "pad_compliance": LaunchConfiguration("pad_compliance"),
            "enable_mtc_execution": "true",
            "world_file": LaunchConfiguration("world_file"),
            "scene_file": LaunchConfiguration("scene_file"),
            "grasp_spin": "1.57079632679",
            "grasp_depth": "0.02",
            "grasp_lateral_offset": "-0.003",
            "grip_target": LaunchConfiguration("grip_target"),
            "open_target": "1.0",
            # The Gazebo hand controller reaches the contact target in the
            # planned execution window at full joint-limit scaling.
            "gripper_motion_scaling": "1.0",
            "motion_velocity_scaling": "1.0",
            "motion_acceleration_scaling": "1.0",
            # Reduce inertial load on the contact-only grasp during the
            # horizontal transport segment.
            "transport_velocity_scaling": LaunchConfiguration("transport_velocity_scaling"),
            "transport_acceleration_scaling": LaunchConfiguration("transport_acceleration_scaling"),
            "transport_keep_orientation": LaunchConfiguration("transport_keep_orientation"),
            "transport_orientation_tolerance": LaunchConfiguration("transport_orientation_tolerance"),
            "place_lower_min": "0.01",
            "place_lower_max": "0.02",
            "place_height_offset": "0.02",
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("publish_table", default_value="true"),
        DeclareLaunchArgument("environment_ready_topic", default_value=""),
        DeclareLaunchArgument("initial_state_ready_topic", default_value=""),
        DeclareLaunchArgument("perception_ready_topic", default_value=""),
        DeclareLaunchArgument("perception_heartbeat_timeout", default_value="1.0"),
        DeclareLaunchArgument("candidate_config", default_value=str(Path(get_package_share_directory("pick_place_mtc")) / "config/baseline_candidates.yaml")),
        DeclareLaunchArgument("candidate_archive", default_value=""),
        DeclareLaunchArgument("candidate_binding_files", default_value="[]"),
        DeclareLaunchArgument("planning_candidates", default_value="5"),
        DeclareLaunchArgument("wrist_camera_sensor", default_value="true"),
        DeclareLaunchArgument("target_capture_service", default_value=""),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("auto_execute", default_value="false"),
        DeclareLaunchArgument(
            "execution_fault_latch_file",
            default_value=os.path.expanduser("~/.ros/pick_place_execution_fault.json")),
        DeclareLaunchArgument("pick_place_attachment", default_value="false"),
        DeclareLaunchArgument("physical_grasp", default_value="true"),
        DeclareLaunchArgument("wrist_camera", default_value="true"),
        DeclareLaunchArgument("pad_compliance", default_value="false"),
        DeclareLaunchArgument("transport_velocity_scaling", default_value="0.15"),
        DeclareLaunchArgument("transport_acceleration_scaling", default_value="0.10"),
        DeclareLaunchArgument("transport_keep_orientation", default_value="false"),
        DeclareLaunchArgument("transport_orientation_tolerance", default_value="0.2"),
        DeclareLaunchArgument("physical_contact", default_value="true"),
        DeclareLaunchArgument("grip_target", default_value="0.40"),
        DeclareLaunchArgument(
            "world_file",
            default_value=str(Path(get_package_share_directory("robot_gazebo")) /
                              "worlds" / "rm65b_pick_place_physical.sdf")),
        DeclareLaunchArgument(
            "scene_file",
            default_value=str(Path(get_package_share_directory("pick_place_demo")) /
                              "config" / "physical_scene.yaml")),
        LogInfo(msg=["Grasp mode: physical_contact=", LaunchConfiguration("physical_contact"),
                     "; physical_grasp=", LaunchConfiguration("physical_grasp"),
                     "; fixed_attachment=", LaunchConfiguration("pick_place_attachment"),
                     "; world=", LaunchConfiguration("world_file")]),
        planner,
        Node(package="pick_place_sim", executable="attachment_transport",
             parameters=[{"use_sim_time": True}], output="screen"),
        Node(package="pick_place_sim", executable="execute_pick_place.py",
             parameters=[{**{name: LaunchConfiguration(name) for name in ("initial_state_ready_topic", "perception_ready_topic", "perception_heartbeat_timeout")},
                          "use_sim_time": True, "auto_execute": LaunchConfiguration("auto_execute"),
                          "execution_fault_latch_file":
                              LaunchConfiguration("execution_fault_latch_file"),
                          "physical_contact": LaunchConfiguration("physical_contact")}], output="screen"),
    ])
