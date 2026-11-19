"""Arm + CTAG gripper + D455 RGB-D with one static colored box.

No inspection task, pick/place nodes, real driver, SDK or serial access.
"""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    if os.environ.get('REALMAN_ENV_PROFILE') == 'hardware' or os.environ.get('ROS_DOMAIN_ID') in {'42', '43'}:
        raise RuntimeError('Open a fresh terminal and source scripts/source_sim_env.sh')
    gazebo = Path(get_package_share_directory('robot_gazebo'))
    bringup = Path(get_package_share_directory('manipulation_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup/'launch/realman_moveit_gz.launch.py')),
            launch_arguments={
                'with_gripper': 'true', 'gripper_model': 'ctag2f120',
                'wrist_camera': 'true', 'wrist_camera_sensor': 'true',
                'world_file': str(gazebo/'worlds/visual_box.sdf'),
                'physical_grasp': 'false', 'enable_mtc_execution': 'false',
                'headless': LaunchConfiguration('headless'),
                'use_rviz': LaunchConfiguration('use_rviz'),
            }.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='inspection_camera_bridge', output='screen',
             arguments=[
                 '/inspection/rgbd/image@sensor_msgs/msg/Image[gz.msgs.Image',
                 '/inspection/rgbd/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                 '/inspection/rgbd/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
             remappings=[('/inspection/rgbd/image', '/camera/color/image_raw'),
                         ('/inspection/rgbd/depth_image', '/camera/depth/image_rect_raw'),
                         ('/inspection/rgbd/camera_info', '/camera/color/camera_info')],
             parameters=[{'use_sim_time': True}]),
    ])
