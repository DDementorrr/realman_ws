"""加载与移动巡检相同 RM65B/F120/D455 MoveIt 模型，不启动 Gazebo 或控制后端。"""
import os
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    if os.environ.get('REALMAN_ENV_PROFILE') != 'simulation' or os.environ.get('ROS_DOMAIN_ID') != '86':
        raise RuntimeError('Source scripts/source_sim_env.sh in simulation domain 86')
    description_share = Path(get_package_share_directory('rm_description'))
    moveit_share = Path(get_package_share_directory('robot_realman_moveit_config'))
    moveit_config = (
        MoveItConfigsBuilder('rm65b', package_name='robot_realman_moveit_config')
        .robot_description(
            file_path=str(description_share/'urdf/rm65b_ctag2f120.urdf.xacro'),
            mappings={'wrist_camera': 'true'})
        .robot_description_semantic(file_path=str(description_share/'config/rm65b.srdf'))
        .robot_description_kinematics(file_path='config/rm65b_deployed_kinematics.yaml')
        .joint_limits(file_path=str(description_share/'config/rm65b_joint_limits.yaml'))
        .trajectory_execution(file_path='config/rm65b_ctag2f120_moveit_controllers.yaml')
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True)
        .planning_pipelines(default_planning_pipeline='ompl', pipelines=['ompl'])
        .to_moveit_configs())
    ompl_file = moveit_share/'config/rm65b_ctag2f120_ompl_planning.yaml'
    moveit_config.planning_pipelines['ompl'] = yaml.safe_load(ompl_file.read_text())
    preload = os.environ.get('REALMAN_MOVEIT_PLUGIN_PRELOAD')
    moveit = Node(
        package='moveit_ros_move_group', executable='move_group',
        parameters=[moveit_config.to_dict(), {'use_sim_time': True,
                    'trajectory_execution.allowed_execution_duration_scaling': 5.0}],
        additional_env={'LD_PRELOAD': preload} if preload else None,
        output='screen')
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[moveit_config.robot_description,
                    {'use_sim_time': True, 'publish_frequency': 250.0}],
        output='screen')
    return LaunchDescription([state_publisher, moveit])
