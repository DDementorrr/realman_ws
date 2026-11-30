"""Read-only demo visualization. No motion publishers or execution controllers."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HW=Path(__file__).resolve().parent.parent


def setup(context):
    urdf=Path(LaunchConfiguration('urdf').perform(context)).read_text()
    return [
        Node(package='rm_driver',executable='rm_driver',parameters=[str(HW/'config/rm65_site_feedback.yaml')],
             condition=IfCondition(LaunchConfiguration('start_driver')),output='screen'),
        Node(package='robot_state_publisher',executable='robot_state_publisher',
             parameters=[{'robot_description':urdf,'use_sim_time':False}],
             condition=IfCondition(LaunchConfiguration('start_rsp')),output='screen'),
        Node(package='realsense2_camera',executable='realsense2_camera_node',
             namespace='/',parameters=[str(HW/'config/d455_deployed.yaml')],
             condition=IfCondition(LaunchConfiguration('start_camera')),output='screen'),
        ExecuteProcess(cmd=['/usr/bin/python3',str(HW/'tools/colorize_depth.py'),
            '--input','/camera/depth/image_rect_raw','--output','/camera/depth/image_colorized','--node-name','raw_depth_colorizer'],
            condition=IfCondition(LaunchConfiguration('start_raw_colorizer')),output='screen'),
        ExecuteProcess(cmd=['/usr/bin/python3',str(HW/'tools/colorize_depth.py'),'--node-name','aligned_depth_colorizer'],
            condition=IfCondition(LaunchConfiguration('start_aligned_colorizer')),output='screen'),
        Node(package='rviz2',executable='rviz2',arguments=['-d',str(HW/'config/joint_demo.rviz')],
             parameters=[{'use_sim_time':False}],output='screen'),
        Node(package='rviz2',executable='rviz2',arguments=['-d',str(HW/'config/d455_images.rviz')],
             parameters=[{'use_sim_time':False}],output='screen',
             condition=IfCondition(LaunchConfiguration('show_camera_rviz')))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('urdf', default_value=str(HW/'src/realman_rm65/rm_description/urdf/rm65b.urdf')),
        DeclareLaunchArgument('start_driver',default_value='false'),
        DeclareLaunchArgument('start_rsp',default_value='true'),
        DeclareLaunchArgument('start_camera',default_value='false'),
        DeclareLaunchArgument('start_raw_colorizer',default_value='true'),
        DeclareLaunchArgument('start_aligned_colorizer',default_value='true'),
        DeclareLaunchArgument('show_camera_rviz',default_value='true'),
        OpaqueFunction(function=setup)])
