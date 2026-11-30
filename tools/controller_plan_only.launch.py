"""Isolated controller-calibrated bare-arm MoveIt. No execution or driver."""
from pathlib import Path
import json
import xml.etree.ElementTree as ET
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    import os
    if os.environ.get('ROS_DOMAIN_ID') != '88':
        raise RuntimeError('Use isolated ROS_DOMAIN_ID=88; never the hardware domain')
    hw = Path(__file__).resolve().parents[1]
    main = Path(__file__).resolve().parents[1]
    cfg = json.loads((hw/'config/reachability_rm65_controller_1p5m.json').read_text())
    urdf = (main/cfg['urdf']).read_text()
    srdf = (main/cfg['srdf']).read_text()
    config = main/'src/realman_rm65/robot_realman_moveit_config/config'
    params = {
        'robot_description': urdf,
        'robot_description_semantic': srdf,
        'robot_description_kinematics': yaml.safe_load((config/'rm65b_deployed_kinematics.yaml').read_text()),
        'robot_description_planning': yaml.safe_load((main/cfg['planning_limits']).read_text()),
        'use_sim_time': False,
        'allow_trajectory_execution': False,
        'moveit_manage_controllers': False,
        'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl',
        'ompl': yaml.safe_load((config/'rm65b_ctag2f120_ompl_planning.yaml').read_text()),
        'publish_robot_description': True, 'publish_robot_description_semantic': True,
    }
    return LaunchDescription([Node(package='moveit_ros_move_group', executable='move_group',
                                   parameters=[params], output='screen')])
