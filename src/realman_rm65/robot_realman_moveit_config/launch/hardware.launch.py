"""Shared calibrated model and MoveIt with explicit hardware-only opt-ins.

Default: feedback visualization and planning. Real driver and execution are off.
固定基准模型负责安装与相机内部TF；RealSense驱动关闭重复TF。
"""
import os
from pathlib import Path
from tempfile import mkdtemp
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def setup(context):
    if os.environ.get('REALMAN_ENV_PROFILE') != 'hardware':
        raise RuntimeError('Source source_hardware_env.sh in a fresh terminal')
    if os.environ.get('ROS_DOMAIN_ID') == '86':
        raise RuntimeError('Hardware must not run in the simulation domain')
    enabled = lambda name: LaunchConfiguration(name).perform(context).lower() == 'true'
    execute, start_driver = enabled('allow_execution'), enabled('start_driver')
    start_camera, start_aruco = enabled('start_camera'), enabled('start_aruco')
    config = Path(get_package_share_directory('robot_realman_moveit_config'))
    model = Path(get_package_share_directory('rm_description'))
    workspace = Path(__file__).resolve().parents[4]
    params_file = LaunchConfiguration('driver_params').perform(context)
    camera_params = LaunchConfiguration('camera_params').perform(context)
    if start_camera and not Path(camera_params).is_file():
        raise RuntimeError('start_camera requires camera_params pointing to a site RealSense YAML')
    if start_driver and (not params_file or not Path(params_file).is_file()):
        raise RuntimeError('start_driver requires an explicit site driver_params file')
    if start_driver:
        driver = yaml.safe_load(Path(params_file).read_text())['rm_driver']['ros__parameters']
        # 仓库模板使用显式占位符，防止未配置现场网络时误启动驱动。
        if (not driver.get('arm_ip') or str(driver['arm_ip']).startswith('REPLACE_WITH_')
                or not driver.get('udp_ip') or str(driver['udp_ip']).startswith('REPLACE_WITH_')):
            raise RuntimeError('Copy the driver template to a local file and set verified arm and host UDP addresses')
        # This official driver always configures UDP and publishes a timer-driven
        # cache. Empty/zero UDP parameters do not enable a TCP polling fallback.
        udp_cycle = driver.get('udp_cycle', 5)
        udp_port = driver.get('udp_port', 8089)
        if (not driver.get('udp_ip') or not isinstance(udp_cycle, int)
                or isinstance(udp_cycle, bool) or udp_cycle < 5 or udp_cycle % 5
                or not isinstance(udp_port, int) or isinstance(udp_port, bool)
                or not 1 <= udp_port <= 65535):
            raise RuntimeError('Invalid UDP feedback configuration: this driver has no TCP polling fallback. '
                               'Use a local RM65 config with the verified host NAT/UDP path; '
                               'udp_cycle must be a positive multiple of 5ms and udp_port must be valid.')
    if start_camera:
        camera_config = yaml.safe_load(Path(camera_params).read_text())
        camera_node = camera_config.get('/camera', camera_config.get('camera', {}))
        camera_parameters = camera_node.get('ros__parameters', {})
        if str(camera_parameters.get('serial_no', '')).startswith('REPLACE_WITH_'):
            raise RuntimeError('Copy the camera template to a local file and set the verified camera serial')
    # 启动时展开统一组合模型；相机安装外参由 d455_camera.xacro 唯一读取 YAML。
    moveit = (MoveItConfigsBuilder('rm65b', package_name='robot_realman_moveit_config')
              .robot_description(file_path=str(model/'urdf/rm65b_ctag2f120.urdf.xacro'),
                                 mappings={'wrist_camera': 'true'})
              .robot_description_semantic(file_path=str(model/'config/rm65b.srdf'))
              .robot_description_kinematics(file_path='config/rm65b_deployed_kinematics.yaml')
              .joint_limits(file_path=str(model/'config/rm65b_joint_limits.yaml'))
              .trajectory_execution(file_path='config/rm65b_hardware_moveit_controllers.yaml')
              .planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)
              .planning_pipelines(default_planning_pipeline='ompl', pipelines=['ompl'])
              .to_moveit_configs())
    # 六轴规划限位随固定基准模型归档，避免依赖临时模型副本。
    # Planning defaults only; real motion is separately gated. Keep the
    # simulation profile unchanged and retain the controller's own MoveJ ramps.
    moveit.joint_limits['robot_description_planning']['default_velocity_scaling_factor'] = 0.05
    moveit.joint_limits['robot_description_planning']['default_acceleration_scaling_factor'] = 0.05
    moveit.planning_pipelines['ompl'] = yaml.safe_load((config/'config/rm65b_ctag2f120_ompl_planning.yaml').read_text())
    moveit_plugin = os.environ.get('REALMAN_MOVEIT_PLUGIN_PRELOAD')
    moveit_env = {'LD_PRELOAD': moveit_plugin} if moveit_plugin else None
    nodes = [
        Node(package='moveit_ros_move_group', executable='move_group', additional_env=moveit_env,
             parameters=[moveit.to_dict(), {'use_sim_time': False,
                         'allow_trajectory_execution': execute,
                         'moveit_manage_controllers': False}], output='screen'),
    ]
    if enabled('start_rsp'):
        nodes.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                          parameters=[moveit.robot_description, {'use_sim_time': False}], output='screen'))
    if start_camera:
        nodes.append(Node(package='realsense2_camera', executable='realsense2_camera_node',
                          namespace='/', parameters=[camera_params], output='screen'))
        ws = workspace
        colorizer = ws/'tools/colorize_depth.py'
        nodes.extend([
            ExecuteProcess(cmd=['/usr/bin/python3', str(colorizer), '--input',
                                '/camera/depth/image_rect_raw', '--output',
                                '/camera/depth/image_colorized', '--node-name',
                                'raw_depth_colorizer'], output='screen'),
            ExecuteProcess(cmd=['/usr/bin/python3', str(colorizer), '--node-name',
                                'aligned_depth_colorizer'], output='screen'),
        ])
    if start_aruco:
        ws = Path(__file__).resolve().parents[4]
        records = ws / 'records'
        records.mkdir(exist_ok=True)
        run_dir = Path(mkdtemp(prefix='commissioning-rm65b-', dir=records))
        nodes.append(ExecuteProcess(cmd=['/usr/bin/python3', str(ws/'tools/commissioning_aruco.py'),
                                         '--output', str(run_dir/'aruco'), '--seconds', '0',
                                         '--size-m', '0.05', '--confirmed-id', '0', '--confirmed-id', '2',
                                         '--confirmed-id', '8', '--confirmed-id', '14', '--confirmed-id', '15'],
                                    output='screen'))
    if enabled('camera_rviz'):
        ws = Path(__file__).resolve().parents[4]
        nodes.append(Node(package='rviz2', executable='rviz2',
                          arguments=['-d', str(ws/'config/visualization/d455_images.rviz')], output='screen'))
    if enabled('use_rviz'):
        nodes.append(Node(package='rviz2', executable='rviz2',
                          arguments=['-d', str(config/'rviz/rm65b_deployed.rviz')],
                          parameters=[moveit.to_dict(), {'use_sim_time': False, 'interface_profile': 'deployed'}],
                          remappings=[('/rm_driver/movej_cmd', '/commissioning/blocked_movej_cmd')],
                          output='screen'))
    if start_driver:
        nodes.append(Node(package='rm_driver', executable='rm_driver', parameters=[params_file], output='screen'))
    if enabled('start_inspection'):
        nodes.append(Node(package='inspection_pkg', executable='align_node', name='align_node',
                          parameters=[{'target_type': 'aruco', 'aruco_len': 0.05,
                                       'plan_execute': False, 'plan_pref_dist': 0.55,
                                       'speed': 5, 'use_fallback_cam': False,
                                       'ik_avoid_collisions': True, 'hard_joint_margin_deg': 5.0,
                                       'ik_margin_min': 0.0, 'plan_margin_min': 0.0,
                                       'plan_dist_n': 6, 'plan_solver_timeout': 0.005,
                                       'plan_time_budget': 20.0, 'plan_max_ik': 1500,
                                       'plan_refine': False}],
                          remappings=[('/rm_driver/movej_cmd', '/commissioning/blocked_align_movej'),
                                      ('/rm_driver/movej_p_cmd', '/commissioning/blocked_align_movejp')],
                          output='screen'))
    if execute:
        nodes.append(Node(package='rm_control', executable='rm_control',
                          parameters=[{'follow': False, 'arm_type': 65}], output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start_driver', default_value='false'),
        DeclareLaunchArgument('driver_params', default_value=''),
        DeclareLaunchArgument('camera_params', default_value=''),
        DeclareLaunchArgument('allow_execution', default_value='false'),
        DeclareLaunchArgument('start_rsp', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('start_camera', default_value='false'),
        DeclareLaunchArgument('start_aruco', default_value='false'),
        DeclareLaunchArgument('start_inspection', default_value='false'),
        DeclareLaunchArgument('camera_rviz', default_value='false'),
        OpaqueFunction(function=setup),
    ])
