"""实机启动入口，沿用已校准的 RM65B 实机配置。"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    hardware_launch = PathJoinSubstitution([
        FindPackageShare('robot_realman_moveit_config'), 'launch', 'hardware.launch.py',
    ])
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(hardware_launch)),
    ])
