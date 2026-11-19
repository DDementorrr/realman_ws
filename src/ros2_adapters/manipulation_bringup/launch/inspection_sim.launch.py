"""Dynamic visual inspection in Gazebo, with no hardware processes."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    if os.environ.get('REALMAN_ENV_PROFILE') != 'simulation' or os.environ.get('ROS_DOMAIN_ID') != '86':
        raise RuntimeError('Source scripts/source_sim_env.sh in a fresh terminal (domain 86)')
    bringup = Path(get_package_share_directory('manipulation_bringup'))
    project = Path(__file__).resolve().parents[4]
    return LaunchDescription([
        DeclareLaunchArgument('world_file', description='Generated random marker scene.sdf'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('mobile_base', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bringup/'launch/realman_moveit_gz.launch.py')),
            launch_arguments={'with_gripper':'true', 'gripper_model':'ctag2f120',
                'wrist_camera':'true', 'wrist_camera_sensor':'true', 'physical_grasp':'false',
                'enable_mtc_execution':'false', 'world_file':LaunchConfiguration('world_file'),
                'mobile_base':LaunchConfiguration('mobile_base'),
                'rviz_config':str(project/'config/inspection_sim.rviz'),
                'headless':LaunchConfiguration('headless'), 'use_rviz':LaunchConfiguration('use_rviz')}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='inspection_camera_bridge',
            arguments=['/inspection/rgbd/image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/inspection/rgbd/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/inspection/rgbd/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
            remappings=[('/inspection/rgbd/image','/camera/color/image_raw'),
                ('/inspection/rgbd/depth_image','/camera/aligned_depth_to_color/image_raw'),
                ('/inspection/rgbd/camera_info','/camera/color/camera_info')],
            parameters=[{'use_sim_time':True}], output='screen'),
    ])
