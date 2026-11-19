"""RM65-BI/CTAG simulation with the deployed official ROS topic contract.

Uses the saved D455 hand-eye frames. No hardware process or deployment edits.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    share=Path(get_package_share_directory('manipulation_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('wrist_camera', default_value='true',
                             description='Include measured D455 TF frames; no simulated image stream'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/realman_moveit_gz.launch.py')),
                                 launch_arguments={'with_gripper':'true','gripper_model':'ctag2f120',
                                                   'wrist_camera':LaunchConfiguration('wrist_camera'),
                                                   'wrist_camera_sensor':'false',
                                                   'headless':LaunchConfiguration('headless'),
                                                   'use_rviz':LaunchConfiguration('use_rviz')}.items())])
