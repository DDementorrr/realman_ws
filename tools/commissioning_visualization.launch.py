"""使用固定校准模型启动只读反馈与规划可视化，不生成运行时模型副本。"""
from pathlib import Path
import yaml
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable, DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    hw=Path(__file__).resolve().parents[1]
    main=Path(__file__).resolve().parents[1]
    cfg=main/'src/realman_rm65/robot_realman_moveit_config/config'
    model=main/'src/realman_rm65/rm_description'
    urdf=(model/'urdf/rm65b.urdf').read_text()
    params={'robot_description':urdf,
            'robot_description_semantic':(model/'config/rm65b.srdf').read_text(),
            'robot_description_kinematics':yaml.safe_load((cfg/'rm65b_deployed_kinematics.yaml').read_text()),
            'robot_description_planning':yaml.safe_load((model/'config/rm65b_joint_limits.yaml').read_text()),
            'use_sim_time':False}
    mg=dict(params)
    mg.update({'allow_trajectory_execution':False,'moveit_manage_controllers':False,
        'planning_pipelines':['ompl'],'default_planning_pipeline':'ompl',
        'ompl':dict(yaml.safe_load((cfg/'ompl_planning.yaml').read_text()),
            planning_plugin='ompl_interface/OMPLPlanner',
            request_adapters='default_planner_request_adapters/AddTimeOptimalParameterization default_planner_request_adapters/ResolveConstraintFrames default_planner_request_adapters/FixWorkspaceBounds default_planner_request_adapters/FixStartStateBounds default_planner_request_adapters/FixStartStateCollision default_planner_request_adapters/FixStartStatePathConstraints'),
        'publish_robot_description':True,'publish_robot_description_semantic':True,
        'publish_planning_scene':True,'publish_geometry_updates':True,
        'publish_state_updates':True,'publish_transforms_updates':True})
    record=hw/'records/commissioning-20261111'
    return LaunchDescription([
        DeclareLaunchArgument('probe',default_value='false',description='Run bounded disconnected panel test instead of normal RViz'),
        SetEnvironmentVariable('RM65B_INTERFACE_PROFILE','deployed'),
        SetEnvironmentVariable('RM65B_DEPLOYED_TIP','Link6'),
        Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[params,{'publish_robot_description':True}],output='screen'),
        Node(package='moveit_ros_move_group',executable='move_group',parameters=[mg],output='screen'),
        Node(executable=str(hw/'build/acceptance_panel/hardware_panel_probe'),
             arguments=[str(hw/'config/visualization/commissioning_hardware.rviz'),str(record/'panel-probe')],
             parameters=[params],remappings=[('/rm_driver/movej_cmd','/commissioning/blocked_movej_cmd')],
             condition=IfCondition(LaunchConfiguration('probe')),output='screen'),
        Node(package='rviz2',executable='rviz2',parameters=[params],
             arguments=['-d',str(hw/'config/visualization/commissioning_hardware.rviz')],
             remappings=[('/rm_driver/movej_cmd','/commissioning/blocked_movej_cmd')],
             condition=UnlessCondition(LaunchConfiguration('probe')),output='screen')])
