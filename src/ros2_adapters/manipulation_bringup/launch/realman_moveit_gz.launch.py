import os
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def continue_on_success(label, next_actions):
    def handle_exit(event, _context):
        if event.returncode == 0:
            return next_actions
        reason = f"{label} failed with exit code {event.returncode}"
        return [LogInfo(msg=f"ERROR: {reason}"), EmitEvent(event=Shutdown(reason=reason))]

    return handle_exit


def launch_setup(context):
    with_gripper = LaunchConfiguration("with_gripper").perform(context).lower() in {"1", "true", "yes"}
    gripper_model = LaunchConfiguration("gripper_model").perform(context)
    if gripper_model != "ctag2f120":
        raise RuntimeError("统一模型只允许标准 CTAG2F120；历史 F110 已归档")
    if not with_gripper:
        raise RuntimeError("巡检仿真统一使用带 D455 和标准 F120 的基准模型；原始裸臂参考见 rm_65_config")
    if not LaunchConfiguration("wrist_camera").perform(context).lower() in {"1", "true", "yes"}:
        raise RuntimeError("基准模型包含固定相机几何，仅可关闭 wrist_camera_sensor")
    deployed = True
    planner_id = LaunchConfiguration("planner_id").perform(context)
    allowed_planners = {
        "RRTConnectkConfigDefault",
        "RRTkConfigDefault",
        "RRTstarkConfigDefault",
        "PRMkConfigDefault",
    }
    if planner_id not in allowed_planners:
        raise RuntimeError("planner_id must be one of: " + ", ".join(sorted(allowed_planners)))

    planning_time = float(LaunchConfiguration("planning_time").perform(context))
    velocity_scaling = float(LaunchConfiguration("velocity_scaling").perform(context))
    acceleration_scaling = float(LaunchConfiguration("acceleration_scaling").perform(context))
    if planning_time <= 0.0:
        raise RuntimeError("planning_time must be positive")
    if not 0.0 < velocity_scaling <= 1.0 or not 0.0 < acceleration_scaling <= 1.0:
        raise RuntimeError("velocity_scaling and acceleration_scaling must be in (0, 1]")

    description_share = Path(get_package_share_directory("rm_description"))
    gazebo_share = Path(get_package_share_directory("robot_gazebo"))
    moveit_share = Path(get_package_share_directory("robot_realman_moveit_config"))
    # MoveIt 与 Gazebo 均从组合 xacro 启动展开，避免绕过 YAML 外参。
    planning_xacro = description_share / "urdf" / "rm65b_ctag2f120.urdf.xacro"
    gazebo_xacro = gazebo_share / "urdf/rm65b_ctag2f120_gz.urdf.xacro"
    world_arg = LaunchConfiguration("world_file").perform(context).strip()
    world = Path(world_arg) if world_arg else gazebo_share / "worlds/empty.sdf"
    if not world.is_file():
        raise RuntimeError(f"Gazebo world file does not exist: {world}")

    moveit_config = (
        MoveItConfigsBuilder("rm65b", package_name="robot_realman_moveit_config")
        .robot_description(file_path=str(planning_xacro), mappings={"wrist_camera": "true"})
        .robot_description_semantic(file_path=str(description_share / "config" / "rm65b.srdf"))
        .robot_description_kinematics(file_path="config/rm65b_deployed_kinematics.yaml")
        .joint_limits(file_path=str(description_share / "config" / "rm65b_joint_limits.yaml"))
        .trajectory_execution(file_path="config/rm65b_ctag2f120_moveit_controllers.yaml")
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True,
        )
        .planning_pipelines(default_planning_pipeline="ompl", pipelines=["ompl"])
        .to_moveit_configs()
    )
    # 实机与仿真共享几何、语义和规划器配置，仅执行控制器不同。
    ompl_file = moveit_share / "config/rm65b_ctag2f120_ompl_planning.yaml"
    moveit_config.planning_pipelines["ompl"] = yaml.safe_load(ompl_file.read_text())
    mobile_base = LaunchConfiguration("mobile_base").perform(context) == "true"
    gazebo_xml = Command([
        FindExecutable(name="xacro"), " ", str(gazebo_xacro),
        " wrist_camera_sensor:=", LaunchConfiguration("wrist_camera_sensor"),
        " mobile_base:=", "true" if mobile_base else "false",
    ])
    gazebo_description = ParameterValue(gazebo_xml, value_type=str)
    headless = LaunchConfiguration("headless").perform(context).lower() in {"1", "true", "yes"}
    # 此次迁移特意在 Humble 上选用 Gazebo Harmonic（gz-sim 8）。
    # 启动本文件前必须先安装 Harmonic 软件包集合。
    # ros_gz_sim 会依据 ``gz_version`` 启动参数自动追加 ``--force-version``。
    # 不要在此重复添加：gz-sim 会拒绝重复的版本标志。
    # gz_args 用于拼接 gz sim 的命令行参数：
    #   -v 3            提升日志级别，便于排查仿真/插件加载问题；
    #   -s              headless 模式下以 server-only 方式运行，不启动 GUI；
    #   末尾的 world 为要加载的 SDF/世界文件路径。
    gz_args = f"-v 3 {'-s ' if headless else ''}{world}"

    # 通过 ros_gz_sim 官方 launch 启动 Gazebo Harmonic 仿真进程。
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ),
        # 特意不加 -r：先完成配置，再解除暂停并激活。
        launch_arguments={"gz_args": gz_args}.items(),
    )
    # 订阅 Gazebo 的 /clock 话题并桥接到 ROS 2，从而驱动 use_sim_time。
    # ``[`` 表示 gz -> ROS 的单向桥接。
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )
    # 将 gazebo_xml 展开得到的机器人模型字符串注入 empty 世界并命名为 rm65b。
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-world", "empty", "-name", "rm65b", "-string", gazebo_xml],
        output="screen",
    )
    # RSP直接加载与MoveIt相同的固定模型，不移除mimic或修改关节类型。
    # publish_frequency 设为 250Hz，保证高频 TF 查询（如视觉伺服/标定）时不为瓶颈。
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[moveit_config.robot_description, {"use_sim_time": True, "publish_frequency": 250.0}],
        output="screen",
    )
    # 第二个 RSP 发布 Gazebo 侧真正使用的描述（含传感器/插件等差异）。
    # 为避免与上面的 RSP 争抢 /robot_description 与 /tf 等话题，
    # 这里统一重映射到 /robot_description_gazebo 及 *_unused 命名空间。
    gazebo_description_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="gazebo_description_publisher",
        parameters=[{"robot_description": gazebo_description, "use_sim_time": True}],
        remappings=[
            ("robot_description", "/robot_description_gazebo"),
            ("joint_states", "/gazebo_description_unused/joint_states"),
            ("/tf", "/gazebo_description_unused/tf"),
            ("/tf_static", "/gazebo_description_unused/tf_static"),
        ],
        output="screen",
    )
    # 静态 TF：把仿真世界坐标系 world 与机器人基座 base_link 对齐，
    # 抬高 0.15m 以匹配机器人放置的平台/地面高度。
    # 仅在非 mobile_base（固定基座）模式下发布；移动底盘自带 odom->base_link。
    world_to_base = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["--frame-id", "world", "--child-frame-id", "base_link", "--z", "0.15"],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )
    # 需要加载的控制器列表：关节状态广播器保证 joint_states 输出，
    # rm_group_controller 负责机械臂轨迹执行；移动底盘存在时再追加底盘控制器。
    controllers = ["joint_state_broadcaster", "rm_group_controller"]
    if mobile_base:
        controllers.append("inspection_base_controller")
    # 第一步：在 Gazebo 仍处于暂停状态时只加载（--inactive）控制器参数，
    # 此时不激活，避免轨迹尚未准备就绪时控制器开始消费数据。
    # 非 headless 的 Gazebo GUI 加载渲染插件可能需要一分多钟，
    # 因此把 controller-manager 等待超时放宽到 180s。
    controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        # 在 Gazebo 暂停期间完成配置；解除暂停后再进行激活。
        # 非 headless 的 Gazebo GUI 加载渲染插件可能需要一分多钟，
        # 之后 controller_manager 才会可用。
        arguments=[*controllers, "--inactive", "--controller-manager-timeout", "180"],
        output="screen",
    )
    # 通过 gz service 调用 WorldControl 服务解除仿真暂停，
    # 让物理引擎在控制器已就绪后才开始推进时间。
    unpause = ExecuteProcess(
        cmd=[
            "gz", "service", "-s", "/world/empty/control",
            "--reqtype", "gz.msgs.WorldControl",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "5000", "--req", "pause: false",
        ],
        output="screen",
    )
    # 第二步：仿真解暂停后，以组为单位一次性激活所有控制器，
    # 保证 joint_state_broadcaster 与轨迹控制器同时开始工作。
    controller_activator = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            *controllers, "--activate-as-group", "--controller-manager-timeout", "180",
            "--switch-timeout", "30",
        ],
        output="screen",
    )
    # 可选 LD_PRELOAD 注入（例如用于运行时打补丁/性能分析），未设置则不注入。
    moveit_plugin = os.environ.get('REALMAN_MOVEIT_PLUGIN_PRELOAD')
    moveit_env = {'LD_PRELOAD': moveit_plugin} if moveit_plugin else None
    # MoveIt 主节点：加载完整 moveit_config（几何/语义/运动学/关节限位/规划管线），
    # 并开启 use_sim_time 与仿真时钟同步。
    # allowed_execution_duration_scaling 放大到 5.0，
    # 避免仿真速度波动导致执行阶段被判超时。
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        additional_env=moveit_env,
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": True},
            {"trajectory_execution.allowed_execution_duration_scaling": 5.0},
        ],
        output="screen",
    )
    # RViz 可视化：可通过 rviz_config 参数覆盖默认配置，
    # 否则按 deployed 标志在部署版与仿真版配置间二选一。
    # 同时把 interface_profile 通过参数与环境变量传入，便于界面/插件区分模式。
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", LaunchConfiguration("rviz_config").perform(context).strip() or
                   str(moveit_share / "rviz" / ("rm65b_deployed.rviz" if deployed else "rm65b.rviz"))],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {"use_sim_time": True, "interface_profile": "deployed" if deployed else "simulation"},
        ],
        additional_env={"RM65B_INTERFACE_PROFILE": "deployed" if deployed else "simulation"},
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        output="screen",
    )
    # 目标位姿执行节点：订阅 /manipulation/rm65b/target_pose，
    # 调用 MoveIt 完成规划并执行。规划组在部署模式使用 rm_group，
    # 仿真模式使用 rm65_arm；其余规划参数由 launch 参数下发。
    target_executor = Node(
        package="manipulation_moveit_adapter",
        executable="target_pose_executor",
        name="rm65b_target_pose_executor",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            {
                "use_sim_time": True,
                "planning_group": "rm_group" if deployed else "rm65_arm",
                "target_topic": "/manipulation/rm65b/target_pose",
                "planner_id": planner_id,
                "planning_time": planning_time,
                "velocity_scaling": velocity_scaling,
                "acceleration_scaling": acceleration_scaling,
            },
        ],
        output="screen",
    )

    # 部署模式下额外启动部署-仿真桥接节点，用于对接实机接口语义。
    bridge = Node(package="rm65b_simulation_adapter", executable="deployed_sim_bridge",
                  parameters=[{"use_sim_time": True}], output="screen") if deployed else None
    return [
        # 设置 GZ_SIM_RESOURCE_PATH，使 Gazebo 能按相对路径解析模型与贴图资源。
        SetEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH",
            os.pathsep.join(
                value for value in [
                    # 让 Gazebo 能找到包内的 description 资源目录
                    str(description_share.parent),
                    # 世界本地的视觉资源（例如 ArUco 标记贴图）
                    # 在 SDF 文件中以文件名形式被引用。
                    str(gazebo_share.parent),
                    os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
                ] if value
            ),
        ),
        gazebo,
        clock_bridge,
        robot_state_publisher,
        gazebo_description_publisher,
        *([] if mobile_base else [world_to_base]),
        spawn_robot,
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_robot,
                on_exit=continue_on_success("RM65B spawn", [controller_spawner]),
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=controller_spawner,
                on_exit=continue_on_success("controller configuration", [unpause]),
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=unpause,
                on_exit=continue_on_success(
                    "Gazebo unpause", [controller_activator]
                ),
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=controller_activator,
                on_exit=continue_on_success(
                    "controller activation", [move_group, rviz, *([bridge] if deployed else [target_executor])]
                ),
            )
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("rviz_config", default_value=""),
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument("with_gripper", default_value="true"),
            DeclareLaunchArgument("gripper_model", default_value="ctag2f120"),
            DeclareLaunchArgument("wrist_camera", default_value="true"),
            DeclareLaunchArgument("wrist_camera_sensor", default_value="true"),
            DeclareLaunchArgument("world_file", default_value=""),
            DeclareLaunchArgument("mobile_base", default_value="false"),
            DeclareLaunchArgument("planner_id", default_value="RRTConnectkConfigDefault"),
            DeclareLaunchArgument("planning_time", default_value="5.0"),
            DeclareLaunchArgument("velocity_scaling", default_value="0.15"),
            DeclareLaunchArgument("acceleration_scaling", default_value="0.15"),
            OpaqueFunction(function=launch_setup),
        ]
    )
