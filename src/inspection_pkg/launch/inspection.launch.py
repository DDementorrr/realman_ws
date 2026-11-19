from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    simulation = LaunchConfiguration('simulation')
    camera = LaunchConfiguration('camera')
    color_profile = LaunchConfiguration('color_profile')
    camera_topic = LaunchConfiguration('camera_topic')
    cmd_timeout = LaunchConfiguration('cmd_timeout')
    speed = LaunchConfiguration('speed')
    target_type = LaunchConfiguration('target_type')
    align = LaunchConfiguration('align')
    arm = LaunchConfiguration('arm')
    vision = LaunchConfiguration('vision')
    tf_from_calibration = LaunchConfiguration('tf_from_calibration')

    return LaunchDescription([
        DeclareLaunchArgument('trajectory_action', default_value='/rm_group_controller/follow_joint_trajectory'),
        DeclareLaunchArgument(
            'simulation',
            default_value='false',
            description='true=仿真(FollowJointTrajectory)，false=真机(rm_driver/movej_cmd)',
        ),
        DeclareLaunchArgument(
            'camera',
            default_value='false',
            description='true=同时启动 Intel RealSense D455 (realsense2_camera)',
        ),
        DeclareLaunchArgument('color_profile', default_value='640x480x15'),
        DeclareLaunchArgument(
            'camera_topic',
            default_value='/camera/color/image_raw',
            description='vision_node 订阅的彩色图话题（与 realsense 实际命名一致）',
        ),
        DeclareLaunchArgument(
            'cmd_timeout',
            default_value='10.0',
            description='真机单次运动/上下电/使能等待超时（秒）；低速大行程建议 30',
        ),
        DeclareLaunchArgument(
            'speed',
            default_value='50.0',
            description='真机运动速度百分比 1~100（点位里 speed 字段可单独覆盖）',
        ),
        DeclareLaunchArgument(
            'target_type',
            default_value='none',
            description='vision 目标类型: none/chessboard/aruco',
        ),
        DeclareLaunchArgument(
            'align',
            default_value='false',
            description='true=同时启动 align_node（视觉闭环对准）',
        ),
        DeclareLaunchArgument(
            'arm',
            default_value='false',
            description='true=启动 arm_node（点位表+MOVEJ/上下电服务；巡检流程不需要，'
                        '它是给二期 UI / 手动兜底用的）',
        ),
        DeclareLaunchArgument(
            'vision',
            default_value='false',
            description='true=启动 vision_node（/inspection/vision/capture 拍照识别；'
                        '巡检流程用 align_node 的 snap_measure，不需要它）',
        ),
        DeclareLaunchArgument(
            'tf_from_calibration',
            default_value='false',
            description='仅独立旧模型时启用；共享模型已发布 Link6->camera_link，不得重复发布',
        ),
        Node(
            package='inspection_pkg',
            executable='arm_node',
            name='arm_node',
            output='screen',
            # 默认不启动：巡检流程不需要它（走 _go_pose.py 直发 MoveJ），
            # 它的服务面是给二期 UI 用的（/inspection/arm/go_stow|go_home|...）。
            # 需要时 arm:=true（连同下方 status 兜底与 calib_node）。
            condition=IfCondition(arm),
            parameters=[{
                'simulation': ParameterValue(simulation, value_type=bool),
                'use_sim_time': ParameterValue(simulation, value_type=bool),
                'trajectory_action': LaunchConfiguration('trajectory_action'),
                'cmd_timeout': ParameterValue(cmd_timeout, value_type=float),
                'speed': ParameterValue(speed, value_type=float),
            }],
        ),
        Node(
            package='inspection_pkg',
            executable='vision_node',
            name='vision_node',
            output='screen',
            # 默认不启动：它的 /inspection/vision/capture 只被 task_node（已废弃）调用；
            # 巡检流程用的是 align_node 的 snap_measure。UI 上线时 vision:=true。
            condition=IfCondition(vision),
            parameters=[{'camera_topic': camera_topic, 'target_type': target_type}],
        ),
        Node(
            package='inspection_pkg',
            executable='tf_from_calibration',
            name='tf_from_calibration',
            output='screen',
            condition=IfCondition(tf_from_calibration),
        ),
        Node(
            package='inspection_pkg',
            executable='align_node',
            name='align_node',
            output='screen',
            condition=IfCondition(align),
            parameters=[{'target_type': target_type}],
        ),
        # D455 相机驱动（可选）：camera:=true 时启动，输出 /camera/* 系列话题
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='camera',
            output='screen',
            condition=IfCondition(camera),
            parameters=[{
                'align_depth.enable': True,          # depth 对齐到 color，方便后续算 3D 点
                'enable_color': True,
                'enable_depth': True,
                'enable_infra1': False,
                'enable_infra2': False,
                'enable_gyro': False,
                'enable_accel': False,
                'pointcloud.enable': False,
                'depth_module.depth_profile': '640x480x15',
                'rgb_camera.color_profile': color_profile,
            }],
        ),
        # task_node 是一次性状态机，按需手动跑：
        #   ros2 run inspection_pkg task_node
    ])
