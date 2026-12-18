# 配置入口与所有权

本目录按运行职责管理配置。调整参数先从本页确认文件所有者、适用范围和调用入口。硬件目录中的 YAML 只保留不含现场端点和序列号的模板，需复制到拓展坞本地配置目录并填写已确认值。

现场文件建议保存在 `$HOME/.config/realman/` 或独立只读挂载目录。不要让运行入口回退到仓库模板；硬件启动脚本在缺少本地参数时会退出。

可将 `profiles/hardware/rm65_site_feedback.yaml` 复制为 `$HOME/.config/realman/site-feedback.yaml`，将 `profiles/hardware/d455_deployed.yaml` 复制为 `$HOME/.config/realman/camera.yaml`，再只在本地文件填写已确认的 IP、UDP 回传地址和相机序列号。启动时分别通过 `REALMAN_SITE_DRIVER_PARAMS`、`REALMAN_SITE_CAMERA_PARAMS` 指向这两个文件。

## 从哪里修改

| 内容 | 当前入口 | 所有者与边界 |
|---|---|---|
| 共用规划默认值 | [`planning/inspection_planning.json`](planning/inspection_planning.json) | 巡检规划维护者。各入口只读取表中列出的字段和覆盖项。仓库根 `config/` 中只有此子目录随硬件镜像发布 |
| 巡检仿真参数 | [profiles/simulation/inspection.json](profiles/simulation/inspection.json) | 固定和移动仿真共享初始姿态与图像配对规则。移动仿真另读取出发与到站容差、反馈时效、站位和视点搜索参数 |
| 移动巡检策略对照 | [`experiments/simulation/`](experiments/simulation/) | 仿真巡检维护者。全量 JSON 预设，由 `--optimization-config` 或 shell 参数选择 |
| 机身/底盘现场能力清单 | [`templates/a2w_site.template.json`](templates/a2w_site.template.json) | 实机适配维护者。待确认项保留为空，默认 `unsupported`，尚无自动装载入口 |
| 地图生成参数 | [`reachability/controller_rm65_1p5m.json`](reachability/controller_rm65_1p5m.json) | 地图生成工具维护者。模型来源留在模型包，开发机 RM4D 路径需单独指定 |
| 驱动冻结基线 | [`baseline/frozen_driver_packages.json`](baseline/frozen_driver_packages.json) | 驱动基线维护者。用于散列核查，不属于实验调参 |
| 相机、机械臂参数模板和历史设备预设 | [`profiles/hardware/`](profiles/hardware/) | 对应设备适配维护者。地址和相机序列号由拓展坞本地配置提供，硬件容器只读挂载 |
| RViz 展示 | [`visualization/`](visualization/) | 对应可视化入口维护者。只改变显示，不定义运动或规划安全条件 |

## 移动仿真怎么选配置

从工作空间运行下列命令，将大写路径和目标数换成当轮输入。

```bash
bash scripts/inspection_sim/run_mobile_multistation.sh SCENE_DIR EXPECTED_COUNT NEW_OUTPUT \
  MAP_DIR config/experiments/simulation/mobile_ik_baseline.json --multi-station
```

1. `SCENE_DIR/scene.sdf` 进入 Gazebo，`SCENE_DIR/collision_map.json` 进入巡检进程的场地碰撞与站位检查。保留来自同一场景的两份输入。评分真值供独立评分器读取。 [多站启动脚本](../scripts/inspection_sim/run_mobile_multistation.sh)
2. 第 4 个参数选 RM4D 数据目录，目录内应有 `rm4d.npz` 和 `manifest.json`。缺省为 `data/reachability/mobile-rm65-20261118`。第 5 个参数选完整的 IK 策略 JSON，缺省为 `mobile_ik_baseline.json`，由脚本传给 `--optimization-config`。底盘站位预算、视点预算及机械臂速度可以通过直接调用 Python 入口的对应参数调整。 [移动巡检 Python 入口](../scripts/inspection_sim/run_mobile_inspection.py)
3. 脚本以 `mobile_base:=true` 调用 `inspection_sim.launch.py`，后者传给 `realman_moveit_gz.launch.py` 并启用 D455 仿真传感器。改场景用 `world_file:=`，控制 RViz 启动用 `use_rviz:=`，展示布局来自 `visualization/inspection_sim.rviz`。MoveIt 和 Gazebo 控制器文件由下方包内调用表定位。 [巡检 launch](../src/ros2_adapters/manipulation_bringup/launch/inspection_sim.launch.py) · [MoveIt 与 Gazebo launch](../src/ros2_adapters/manipulation_bringup/launch/realman_moveit_gz.launch.py)

## JSON 字段说明

JSON 标准没有注释语法。以下说明是严格 JSON 配置的中文注释来源，编辑字段时与对应文件一起维护。

### 共用规划默认值

[`planning/inspection_planning.json`](planning/inspection_planning.json) 是应用程序构造 MoveIt 请求时使用的默认值来源之一。当前各入口读取范围如下。

| 入口 | 从共用 JSON 读取 | 运行时覆盖或独立默认值 |
|---|---|---|
| 固定基座仿真 `run_inspection.py` | `planner_id`，文件不存在时回退到 `RRTConnectkConfigDefault` | `--planner-id` 可覆盖。距离与速度分别用 `--distance` 和 `--speed-percent`，默认 0.55 m 和 15。`planning_time_s` 不由此入口读取 |
| 移动仿真 `run_mobile_inspection.py` | `planner_id` 在解析 CLI 后从共用 JSON 读取并赋值；该入口不提供 `--planner-id` | 优化策略 JSON 由 `--optimization-config` 指定，默认 baseline。速度默认 40，可用 `--speed-percent` 覆盖；Link1 扫描阶段可被所选预设中的 `flow_optimization.link1_scan_speed_percent` 临时覆盖，阶段结束后恢复。路径/执行时间由调用代码传入。除 `planner_id` 外，共用 JSON 的 `planning_time_s` 不由此入口读取 |
| 硬件 V2 `hardware_auto_inspection_v2.py` | `planner_id`、`planning_time_s` | `--planner-id`、`--planning-time` 分别覆盖文件值。速度由 `--speed-percent` 独立设置，默认 15。源码与 symlink-install 优先从源码工作区根读取；普通安装通过 ament 包前缀回推工作区配置。若两个位置都没有文件，回退为 RRTConnect 和 2 秒；普通安装分支尚未在本轮实际构建验证 |
| 离线请求回放 `replay_ordering_decision_requests.py` | `planner_id` | 回放程序直接读取 |

`planning_time_s` 的单位为秒，仅硬件 V2 读取。`speed_percent`、`view_distance_m` 和 `route_policy` 仍在共用文件中，以上 Python 入口均未从该文件读取这三个字段。规划 JSON 与 ROS launch 的 MoveIt 参数是独立入口；`realman_moveit_gz.launch.py` 的 launch 参数不会自动从此 JSON 读取。

配置路径在源码中相对工作区根目录。`run_inspection.py`、`run_mobile_inspection.py` 和 `replay_ordering_decision_requests.py` 用源码文件位置定位工作区；硬件 V2 先尝试源码树位置，普通安装时再用 `inspection_pkg` ament prefix 的上级目录定位工作区。Dockerfile 将 `config/planning/` 复制到 `/root/realman_ws`，并以 `--symlink-install` 构建，因此硬件入口优先命中源码链接路径。普通安装回退路径由静态调用关系确认，本轮没有另做普通安装构建验证。

`realman_moveit_gz.launch.py` 将它自己的 `planner_id`、`planning_time`、`velocity_scaling` 和 `acceleration_scaling` launch 参数传给 `target_pose_executor`，处理 `/manipulation/rm65b/target_pose` 上的目标。巡检 Python 入口独立构造 MoveIt 请求，使用上表的 JSON 默认值与 CLI 覆盖。 [仿真 MoveIt launch](../src/ros2_adapters/manipulation_bringup/launch/realman_moveit_gz.launch.py) · [巡检请求实现](../scripts/inspection_sim/run_inspection.py)

### 仿真入口参数

[inspection.json](profiles/simulation/inspection.json) 由 [simulation_profile.py](../scripts/inspection_sim/simulation_profile.py) 读取。文件位置相对源码解析，整份生效配置与来源随任务写入 `session.json`。修改配置后重新启动任务。共用算法只接收调用方传入的数据。

| 分组 | 控制内容 |
|---|---|
| `home_joint_state_rad` | 六个初始关节角，按 joint1 至 joint6 排列，单位 rad。扫描后可按观测调整运输姿态 |
| `departure_tolerances` 和 `arrival_tolerances` | 出发和到站分别使用 x、y、yaw、高度四项容差。出发偏航 0.010 rad，到站偏航 0.012 rad。位置单位 m |
| `feedback_freshness_s` | 底盘反馈允许的最大年龄，按单调时钟核对 |
| `station_search` | 候选底盘高度范围与步长、沿目标法线的间距窗口、切向偏移上限、目标避让距离和导航余量，单位 m |
| `view_search` | 首阶段视点数量与耗时分别取 CLI 和配置上限的较小值，默认至多 20 个、3 秒。后续两阶段分别使用 CLI 的完整限额。`max_joint_delta_rad` 和 `min_joint_margin_ratio` 按阶段 0、1、2 给出最大单关节变化和最小归一化限位余量。等于阈值时允许继续检查 |
| `image_sync` | 图像的未来容差和年龄上限、深度与关节配对偏差、关节复查窗口，单位 s。静止多站采集可等待多组新帧，扫描和限时恢复仍按各自预算执行 |

在线移动巡检、候选池回放、站内顺序比较和两种 IK 回放共用当前三阶段关节门槛。复现旧实验时应核对当时的参数。旧记录缺少该分组时，原始变化上限为 2.0、2.6、3.0 rad，余量下限为 0.10、0.05、0.02。这些值仅用于仿真筛选。

底盘模型的安装偏移、占地几何和关节行程仍由仿真模型约束。实验策略文件按任务选用，不覆盖本表中的仿真参数。旧运行记录中的配置只用于复核。

### 仿真实验预设

[`experiments/simulation/`](experiments/simulation/) 内多个预设使用相同的候选搜索结构：

- `name` 用于记录当前选择的预设身份，不能代替内容散列。
- `request_jsonl` 控制是否保存 IK 请求细节。
- `seed_pool` 控制 RM4D、邻近滚转、当前关节和零位等 IK 初值来源、排序、去重及缓存。
- `roll_prefilter` 控制逆解前的距离壳层、安全高度和仿真底盘包络筛选。
- `roll_select_mode`、`roll_top_k`、`max_ik_per_roll` 和 `max_solutions_per_roll` 控制候选姿态枚举及逆解预算。
- `cross_roll_selection.weights` 设置关节距离、限位余量、奇异性和间隙的排序权重。
- `flow_optimization` 是扫描、复测帧复用等实验开关。它只描述配置值，不证明该实验已通过。
- `staged_ik` 和 `station_visit_order` 分别启用分阶段 IK 搜索及预计轨迹时间排序。
- `nomination_neighbor_distance_m` 控制多站候选提名的邻域距离，缺省保留当前仿真值 0.85 m。提名组不等于任务覆盖结果。

这些策略 JSON 是完整文件，由 shell/CLI 显式选择，不做 JSON 继承或多文件合并。位置参数经多站 shell 从工作区根传递；直接调用 Python 时，相对 `--optimization-config` 路径按当前工作目录解析。上述安全高度、底盘尺寸、速度和时间都属于仿真实验参数。迁入硬件配置前，需要重新定义来源并以真实模型/反馈校准。

### 地图生成输入

[`reachability/controller_rm65_1p5m.json`](reachability/controller_rm65_1p5m.json) 保存地图采样所需的模型身份和离散参数：

- `urdf`、`planning_limits`、`interface_contract` 和 `srdf` 由 `scripts/reachability/model.py` 按工作区根目录解析，指向仓库模型、关节限制、接口定义和规划语义文件。
- `rm4d_repo` 由生成工具按当前工作目录解析，目前记录的是开发机绝对路径 `/home/ww/rm4d`；目标机重建时必须显式替换并提供匹配源码。
- `seed` 和 `samples` 决定随机采样序列及样本数，`chunk_size` 控制分批处理规模。
- `voxel_m`、`orientation_bins`、`theta_bins` 和 `representatives` 决定位置/朝向离散和每格保留数量。
- `xy_limits`、`z_limits` 描述地图工作范围，单位米。

生成工具通过 `scripts/reachability/run.py --config config/reachability/controller_rm65_1p5m.json` 显式选择此配置，然后指定输出目录和子命令。该 CLI 的 `--config` 默认是 `scripts/reachability/config/smoke.json`；`sample --samples` 覆盖配置中的 `samples`。固定基座仿真、模型校验及部分回放工具从源码直接读取 controller 配置，不受 run.py 的 CLI 覆盖影响。配置中的仓库相对模型文件由 `scripts/reachability/model.py` 按工作区根解析，`rm4d_repo` 则按进程当前目录解析且当前为开发机绝对路径。移动巡检使用 `--map-data` 选择生成后的地图目录。查询命中只用于候选筛选，不能代替逆解、限位、碰撞和连续路径检查。 [地图生成入口](../scripts/reachability/run.py)

### A2-W 现场能力模板

[`templates/a2w_site.template.json`](templates/a2w_site.template.json) 中所有 `null` 都代表尚未录入并验证：

- `physical_backend`、`confirmed_firmware`、`vendor_approved_sdk_commit` 标识实机后端、固件与许可使用的 SDK 版本。
- `site_interface_name`、`site_device_address` 记录现场接口类型和地址。
- `command_frame_units_and_signs`、`allowed_modes_and_motion_limits` 记录命令坐标、单位、正方向和限制。
- `stop_watchdog_and_disconnect_contract` 记录停止、看门狗和断连行为。
- `localization_frame_and_clock`、`settled_pose_source_and_tolerance` 记录定位坐标系、时间基准、到位反馈和误差范围。
- `deck_height_to_vendor_height_calibration`、`loaded_mass_center_of_gravity_and_calibration` 记录拓展坞高度映射和负载标定。
- `site_signoff` 记录现场审核状态。模板本身不被启动器读取，也不构成设备能力声明。

包内配置由拥有它的 ROS 包维护，实际加载入口和适用范围见下方调用表。配置文件存在于包内不代表它会被当前默认 launch 读取。

## 2026-12-15 配置调用复核

本次按活动源码、shell/launch 入口、当前指南、历史实验命令和 records 中保存的 session 配置核对了根 `config/` 与包内配置。

| 分类 | 所有者 | 当前调用入口与运行环境 | 复核结论 |
|---|---|---|---|
| `planning/` | 共用巡检规划 | `run_inspection.py`、`run_mobile_inspection.py`、硬件 V2 的 `planning_defaults()` 和排序请求回放按路径读取 | 字段读取范围和覆盖方式见上表 |
| `experiments/simulation/` | 仿真巡检 | 多站与单站 shell 脚本将 `IK_CONFIG` 传给 `run_mobile_inspection.py`，仿真环境读取 JSON | 14 份预设均保留，历史记录仍使用根路径别名 |
| `profiles/hardware/` | RM65、D455 及现场适配维护者 | 手工复制到现场配置目录；硬件启动脚本只接受 `REALMAN_SITE_*_PARAMS` 指定的本机文件 | 仓库文件是模板或历史样本，不是自动加载的现场 profile |
| `templates/` | A2-W 实机适配 | 人工记录待确认能力，不由启动入口读取 | 内容未确认时表示 unsupported |
| `reachability/` | 地图生成与候选回放工具 | `scripts/reachability/run.py` 通过 `--config` 选择。固定基座仿真 `run_inspection.py`、部分候选回放和模型校验脚本直接读取 | 保存采样参数，地图样本由生成工具输出。移动仿真从 `--map-data` 选择地图目录 |
| `baseline/` | 驱动基线维护者 | `scripts/check_frozen_driver_packages.py` 和迁移清单检查 | 只用于冻结文件散列比对 |
| `visualization/` | 各 RViz 启动入口维护者 | 仿真 launch、硬件 launch、`show_rviz.py`、commissioning 和 joint-demo launch | 只定义显示。没有源码引用的文件仍保留手动/历史用途 |

包内配置所有权按包划分，不与根配置重复。`rm_description` 管理模型、限位和相机标定，仿真与实机共同使用；`robot_realman_moveit_config` 管理 MoveIt；`robot_gazebo` 管理仿真控制器；`inspection_pkg` 管理巡检任务、点位和初始姿态；`rm_driver`、`realsense-ros` 分别管理厂商机械臂驱动和相机驱动参数；`ros2_adapters` 管理各自接口参考参数。

### 包内配置的实际调用链

| 配置所有者 | 配置内容 | 实际读取者与运行环境 | 当前判定 |
|---|---|---|---|
| `inspection_pkg` | `waypoints.yaml` | `arm_node.py` 与 `record_waypoint.py` 通过 `waypoints_store.resolve_waypoints_path()` 读取；ROS 巡检/点位记录。可由 `waypoints_file` 参数或 `INSPECTION_WAYPOINTS_FILE` 覆盖。源码链接安装可能读写源码文件，普通安装默认使用 `~/.config/inspection_pkg/waypoints.yaml` | 运行配置，点位记录由本包所有 |
| `inspection_pkg` | `calibration_poses.yaml` | `calib_node.py` 通过 `get_package_share_directory('inspection_pkg')` 读取；手眼标定采样流程，自动采样可能驱动机械臂 | 运行输入，由本包所有 |
| `inspection_pkg` | `site_markers_base_provisional.yaml` | `site_inspection_walkthrough.py` 默认从包 share 读取；仿真初始姿态已独立放在 `profiles/simulation/inspection.json`。用于临时/历史站点标记及 Home 姿态，不应被误认为已标定的实机地图 | 应用数据；仿真/显式人工流程，保留原 owner |
| `rm_description` | `controller_model.yaml`、`d455_deployed_calibration.yaml`、`d455_device_frames.yaml` | `rm65b_controller.urdf.xacro` 和 `d455_camera.xacro` 通过 `xacro.load_yaml()` 读取；MoveIt、Gazebo和模型发布使用相同组合模型 | 活动模型输入，实机与仿真共用 |
| `rm_description` | `d455_sim_sensor.yaml` | Gazebo 传感器 xacro `robot_gazebo/urdf/d455_sensor.xacro` 读取 | 仅仿真传感器参数 |
| `rm_description` | `rm65b.srdf`、`rm65b_joint_limits.yaml` | 硬件 launch、Gazebo MoveIt launch、MoveIt 排序 launch、commissioning 工具读取 | 活动语义模型和规划限制，实机与仿真共用 |
| `rm_description` | `controller_dh_20261111.json`、`model_manifest.json` | `tools/joint_demo.sh` 调用模型描述检查；`tools/joint_demo.py` 和 `hardware_auto_inspection_v2.py` 读取模型清单；同步与工作区校验脚本也读取清单 | 模型来源/完整性证据，不是控制器运行参数 |
| `robot_realman_moveit_config` | `rm65b_deployed_kinematics.yaml`、`rm65b_hardware_moveit_controllers.yaml`、`rm65b_ctag2f120_ompl_planning.yaml` | `robot_realman_moveit_config/launch/hardware.launch.py` 显式加载；Gazebo MoveIt launch 也显式选择 deployed kinematics 和 F120 OMPL 文件 | 活动实机/仿真规划配置；硬件执行控制器配置按环境区分 |
| `robot_realman_moveit_config` | `rm65b_ctag2f120_moveit_controllers.yaml`、`rm65b_ctag2f120_ompl_planning.yaml` | `manipulation_bringup/launch/realman_moveit_gz.launch.py` 和 `inspection_sim/moveit_only_ordering.launch.py` 显式加载控制器/规划配置；`tools/controller_plan_only.launch.py` 也读取 F120 OMPL 参数 | 活动仿真/离线规划配置；F120 OMPL 规划文件同时由硬件 launch 读取 |
| `robot_realman_moveit_config` | `ompl_planning.yaml` | `tools/commissioning_visualization.launch.py` 明确读取。硬件及 Gazebo launch 的 `MoveItConfigsBuilder` 会先从该默认文件构造 pipeline，随后分别将 pipeline 覆盖为 `rm65b_ctag2f120_ompl_planning.yaml` | 仍有独立调用，且被 launch builder 初始读取；不可按“通用文件”名称判为冗余 |
| `robot_realman_moveit_config` | `rm65b_kinematics.yaml`、`rm65b_moveit_controllers.yaml` | 当前硬件、Gazebo与排序 launch 都显式指定其他文件。仓库 records 保存了这两个文件的构建/运行输入散列，指南引用过 `rm65b_kinematics.yaml` | 当前主要巡检入口未选用，保留历史/兼容用途；不据此删除 |
| `robot_gazebo` | `rm65b_ctag2f120_controllers.yaml` | Gazebo 组合模型 xacro 的 `<parameters>` 指向此文件，由 Gazebo ros2_control 加载 | 活动 F120 仿真控制器 |
| `robot_gazebo` | `rm65b_controllers.yaml` | 当前 Gazebo 组合 xacro 指向 F120 专用文件；全工作区活动源码未发现该通用文件的读取者 | 当前主仿真入口未使用，保留待查来源，不据此删除 |
| `rm_65_config` | 原始 RM65 的 URDF、SRDF、joint/kinematics、controller 和 RViz YAML | 本包自带的 `demo.launch.py`、`move_group.launch.py`、`moveit_rviz.launch.py`、`rsp.launch.py`、`spawn_controllers.launch.py` 等通过 `MoveItConfigsBuilder('rm_65_description', ...)` 加载 | 原始裸臂参考/独立演示入口。统一巡检流程使用 `rm_description` 校准组合模型，不混作当前 F120 模型 |
| `rm_driver` | `rm_65_config.yaml`、其余机型 YAML | `rm_65_driver.launch.py`、`rm_63_driver.launch.py`、`rm_75_driver.launch.py`、`rm_eco62/63/65_driver.launch.py`、`rm_gen72_driver.launch.py` 各自按机型读取；`rm_rx75_driver.launch.py` 同时读取左右臂配置 | 驱动包所有机型参数，当前 RM65 实机入口使用 RM65 文件；其余机型文件供驱动包相应 launch 使用 |
| `rm65b_deployment_adapter` | `d455_camera_info_reference.yaml`、`d455_observed_driver.yaml`、`d455_perception_topics.yaml` | `scripts/import_deployed_camera.py` 从历史数据生成/更新；对应校准报告解释其来源。未发现 ROS 节点或 launch 在运行时加载这些文件 | 离线取证/集成参考，不是启动参数；包负责保存，不代表 deployment 节点消费 |
| `realsense2_camera` 示例 | `examples/launch_params_from_file/config/config.yaml` | RealSense 官方 `launch_params_from_file` 示例由示例 launch 读取 | 仅示例环境，不是硬件 bringup 默认相机配置；硬件入口要求显式现场 YAML |

本表区分了“文件由哪个包维护”和“哪个入口真正读取”。没有活动调用者的候选仍需结合其历史记录、包自带 demo 和外部手工入口判断；本轮没有删除包内配置。

根目录的 35 个旧路径均为有效相对符号链接。活动源码大多已经使用分类后路径，但历史指南、records 中保存的运行参数和手工命令仍引用旧路径。逐项核查后，没有足够证据认定某个链接已可安全退役，因此本轮全部保留。`profiles/hardware/` 中另外两个 WSL 别名也保留为原参数名的兼容符号链接；当前脚本要求显式指定本地参数文件，未发现仓库内对这两个别名的活动读取。后续需确认外部手工调用迁移并明确兼容期，才可再次评估退役。当前没有统一 profile 加载器，硬件模板的现场值依旧通过外部只读文件显式提供。

## 路径兼容与加载规则

- 规划默认和 14 个移动实验预设共 15 个原路径，10 个硬件 YAML，7 个 RViz 文件和模板、冻结基线、地图生成参数的原路径，均为相对符号链接并指向唯一文件。修改旧路径会更新分类后的文件。
- 新命令使用分类后的路径。旧命令、历史报告和外部调用继续通过链接工作。后续只有在调用方核查完成后才考虑移除链接，本轮不设强制移除日期。
- 实验预设仍是完整 JSON，不引入继承或叠加规则。数值、内容散列和 CLI 参数优先级保持原行为，文件路径随迁移改变。
- 多站仿真预设可用 `nomination_neighbor_distance_m` 显式调节目标邻域提名距离；未设置时沿用已有 0.85 m 仿真规则。候选距离只是搜索启发式，不等于任务覆盖距离。
- `planning` 是共用默认值。`experiments/simulation` 中的容差、机身高度及速度是仿真实验输入，使用这些预设不能证明实机安全。
- 实机容器包含 `planning`，不包含仿真实验预设、`profiles/hardware` 下的候选 YAML 或地图。运行命令传入现场已确认参数和地图，并按实机指南只读挂载。
- 仿真入口从 `profiles/simulation/inspection.json` 读取初始关节、到站容差和反馈时效，在 `session.json` 中保存来源和生效参数。扫描结束后运输姿态由实测最佳组决定。出发前的姿态核查仍使用独立的偏航门限。当前尚无统一运行 profile schema。长期目标是显式装载共用策略、一个环境的接口配置和一个任务预设，保存最终生效值及其来源。未来核心只接收已解析的数据，不自行找文件。

## 文件清单

下表覆盖整理前 35 个 Git 跟踪配置。JSON 语法不支持注释，因此用途、字段意义和来源统一记在本索引；YAML 与 RViz 文件在文件头附有中文说明。格式检查不证明设备地址、标定和安全约束正确。未发现活动源码直接引用的文件仍可能由命令行或历史记录使用。

| 当前文件 | 格式与作用 | 使用入口与适用范围 | 状态与后续处理 |
|---|---|---|---|
| [`templates/a2w_site.template.json`](templates/a2w_site.template.json) | JSON，A2-W Pro 待确认能力清单 | 手动核查，硬件 | 样例，无活动自动装载入口，原路径链接兼容 |
| [`visualization/commissioning_camera.rviz`](visualization/commissioning_camera.rviz) | RViz YAML，显示配置 | 未发现活动源码直接引用，待核实手动/历史调用 | 已归入 visualization，显示专用 |
| [`visualization/commissioning_hardware.rviz`](visualization/commissioning_hardware.rviz) | RViz YAML，显示配置 | `commissioning_visualization.launch.py` | 已归入 visualization，显示专用 |
| [`visualization/d435_images.rviz`](visualization/d435_images.rviz) | RViz YAML，显示配置 | 未发现活动源码直接引用，待核实手动/历史调用 | 已归入 visualization，显示专用 |
| [`profiles/hardware/d435_usb2_low_test.yaml`](profiles/hardware/d435_usb2_low_test.yaml) | ROS 参数 YAML，D435 USB 2.0 低带宽测试模板 | 手动配置，填写本地序列号 | 相机序列号为占位符，不可直接启动 |
| [`profiles/hardware/d435_usb2_test.yaml`](profiles/hardware/d435_usb2_test.yaml) | ROS 参数 YAML，D435 USB 2.0 带宽测试模板 | 手动配置，填写本地序列号 | 相机序列号为占位符，不可直接启动 |
| [`profiles/hardware/d455_deployed.yaml`](profiles/hardware/d455_deployed.yaml) | ROS 参数 YAML，D455 本地配置模板 | `start_hardware_stack_udp.sh`、`start_d455_manual.sh`；两者要求显式本地参数路径 | 相机序列号为占位符，复制到拓展坞本地后填写 |
| [`visualization/d455_images.rviz`](visualization/d455_images.rviz) | RViz YAML，显示配置 | `hardware.launch.py`、`joint_demo_view.launch.py` | 已归入 visualization，显示专用 |
| [`profiles/hardware/d455_site_all_sensors.yaml`](profiles/hardware/d455_site_all_sensors.yaml) | ROS 参数 YAML，D455 全传感器测试模板 | 手动配置，填写本地序列号 | 相机序列号为占位符，不可直接启动 |
| [`profiles/hardware/d455_site_rgbd.yaml`](profiles/hardware/d455_site_rgbd.yaml) | ROS 参数 YAML，D455 RGB-D 测试模板 | 手动配置，填写本地序列号 | 相机序列号为占位符，不可直接启动 |
| [`baseline/frozen_driver_packages.json`](baseline/frozen_driver_packages.json) | JSON，schema 1 驱动散列 | check_frozen_driver_packages | 冻结证据，原路径链接兼容 |
| [`profiles/hardware/hardware_site_params_20261113.yaml`](profiles/hardware/hardware_site_params_20261113.yaml) | ROS 参数 YAML，设备/现场预设 | 未发现活动源码直接引用，待核实手动/历史调用 | 已归入 profiles/hardware，历史/现场候选值须重新确认 |
| [`planning/inspection_planning.json`](planning/inspection_planning.json) | JSON，多个入口读取规划器默认值，硬件 V2 也读取规划时间 | 字段读取入口及 CLI 覆盖见“共用规划默认值”表；Docker 显式复制 | 已迁移，原路径链接兼容 |
| [`visualization/inspection_sim.rviz`](visualization/inspection_sim.rviz) | RViz YAML，显示配置 | `show_rviz.py`、`inspection_sim.launch.py` | 已归入 visualization，显示专用 |
| [`visualization/joint_demo.rviz`](visualization/joint_demo.rviz) | RViz YAML，显示配置 | `joint_demo_view.launch.py` | 已归入 visualization，显示专用 |
| [`experiments/simulation/mobile_flow_A_baseline.json`](experiments/simulation/mobile_flow_A_baseline.json) | JSON，扫描与复测流程对照 | 移动巡检启动器的 IK_CONFIG 参数，仿真 | 已迁移，原路径链接兼容 |
| [`experiments/simulation/mobile_flow_R_remeasure_reuse.json`](experiments/simulation/mobile_flow_R_remeasure_reuse.json) | JSON，扫描与复测流程对照 | 移动巡检启动器的 IK_CONFIG 参数，仿真 | 已迁移，原路径链接兼容 |
| [`experiments/simulation/mobile_flow_SR_combined.json`](experiments/simulation/mobile_flow_SR_combined.json) | JSON，扫描与复测流程对照 | 移动巡检启动器的 IK_CONFIG 参数，仿真 | 已迁移，原路径链接兼容 |
| [`experiments/simulation/mobile_flow_S_link1_scan.json`](experiments/simulation/mobile_flow_S_link1_scan.json) | JSON，扫描与复测流程对照 | 移动巡检启动器的 IK_CONFIG 参数，仿真 | 已迁移，原路径链接兼容 |
| [`experiments/simulation/mobile_flow_S_link1_scan_v1.json`](experiments/simulation/mobile_flow_S_link1_scan_v1.json) | JSON，扫描与复测流程对照 | 移动巡检启动器的 IK_CONFIG 参数，仿真 | 已迁移，原路径链接兼容，历史 fast_unvalidated 预设保留 |
| [`experiments/simulation/mobile_ik_baseline.json`](experiments/simulation/mobile_ik_baseline.json) | JSON，IK/站内排序对照 | 移动巡检启动器的 IK_CONFIG 参数，仿真 | 已迁移，原路径链接兼容 |
| [`experiments/simulation/mobile_ik_baseline_prefilter_cross_roll.json`](experiments/simulation/mobile_ik_baseline_prefilter_cross_roll.json) | JSON，IK/站内排序对照 | 移动巡检启动器的 IK_CONFIG 参数，仿真 | 已迁移，原路径链接兼容 |
| [`experiments/simulation/mobile_ik_baseline_prefilter_fixed.json`](experiments/simulation/mobile_ik_baseline_prefilter_fixed.json) | JSON，IK/站内排序对照 | 移动巡检启动器的 IK_CONFIG 参数，仿真 | 已迁移，原路径链接兼容 |
| [`experiments/simulation/mobile_ik_baseline_prefilter_fixed_cache.json`](experiments/simulation/mobile_ik_baseline_prefilter_fixed_cache.json) | JSON，IK/站内排序对照 | 移动巡检启动器的 IK_CONFIG 参数，仿真 | 已迁移，原路径链接兼容 |
| [`experiments/simulation/mobile_ik_baseline_prefilter_new_map.json`](experiments/simulation/mobile_ik_baseline_prefilter_new_map.json) | JSON，IK/站内排序对照 | 移动巡检启动器的 IK_CONFIG 参数，仿真 | 已迁移，原路径链接兼容 |
| [`experiments/simulation/mobile_ik_optimized_full.json`](experiments/simulation/mobile_ik_optimized_full.json) | JSON，IK/站内排序对照 | 移动巡检启动器的 IK_CONFIG 参数，仿真 | 已迁移，原路径链接兼容 |
| [`experiments/simulation/mobile_ik_optimized_pruned.json`](experiments/simulation/mobile_ik_optimized_pruned.json) | JSON，IK/站内排序对照 | 移动巡检启动器的 IK_CONFIG 参数，仿真 | 已迁移，原路径链接兼容 |
| [`experiments/simulation/mobile_ik_staged.json`](experiments/simulation/mobile_ik_staged.json) | JSON，IK/站内排序对照 | 移动巡检启动器的 IK_CONFIG 参数，仿真 | 已迁移，原路径链接兼容 |
| [`experiments/simulation/mobile_station_time_order.json`](experiments/simulation/mobile_station_time_order.json) | JSON，IK/站内排序对照 | 移动巡检启动器的 IK_CONFIG 参数，仿真 | 已迁移，原路径链接兼容 |
| [`reachability/controller_rm65_1p5m.json`](reachability/controller_rm65_1p5m.json) | JSON，schema 1 地图生成配置 | reachability/run、候选回放工具，离线 | 原路径链接兼容，RM4D 来源含开发机路径 |
| [`visualization/rm65_controller_model.rviz`](visualization/rm65_controller_model.rviz) | RViz YAML，显示配置 | 未发现活动源码直接引用，待核实手动/历史调用 | 已归入 visualization，显示专用 |
| [`profiles/hardware/rm65_site_feedback.yaml`](profiles/hardware/rm65_site_feedback.yaml) | ROS 参数 YAML，RM65 UDP 反馈配置模板 | `start_hardware_stack_udp.sh`、`hardware.launch.py`；两者使用显式本地路径 | 唯一模板；IP 地址为占位符，复制到拓展坞本地后填写 |
| [`profiles/hardware/rm65_site_feedback_fixed.yaml`](profiles/hardware/rm65_site_feedback_fixed.yaml) | 兼容链接，旧 WSL 配置路径 | 历史命令/手动配置 | 指向唯一模板；网络地址由本地配置填写，不再维护重复副本 |
| [`profiles/hardware/rm65_site_tcp_only.yaml`](profiles/hardware/rm65_site_tcp_only.yaml) | ROS 参数 YAML，TCP-only 负例诊断模板 | `diagnose_driver.sh` 通过本地参数路径加载 | 地址为占位符，反馈预期失败 |
| [`profiles/hardware/rm65_site_wsl_udp.yaml`](profiles/hardware/rm65_site_wsl_udp.yaml) | 兼容链接，旧 WSL UDP 配置路径 | 历史命令/手动配置 | 指向唯一模板；网络地址由本地配置填写，不再维护重复副本 |

根目录配置文件基线为整理前 Git 清单中的 35 项。15 个规划/实验 JSON、1 个硬件模板、1 个驱动基线、1 个地图生成配置、7 个 RViz 文件和 10 个硬件 YAML 已按归属分类到子目录。原路径均保留相对链接。硬件 YAML 已去除已知设备 IP、主机 UDP 地址和相机序列号，现场参数只从拓展坞本地只读文件加载。

RM65 UDP 参数的三个旧模板只有注释和历史回传地址不同。回传地址现统一由拓展坞本地文件提供，解析后的参数相同，因此 `rm65_site_feedback_fixed.yaml` 与 `rm65_site_wsl_udp.yaml` 是指向 `rm65_site_feedback.yaml` 的兼容链接。根目录同名旧路径也继续解析到这些路径，不要在别名上单独加入参数。

## 离线检查

复用现有迁移检查入口，不新增独立检查脚本。

```bash
python3 scripts/verify_migration_manifest.py --configs-only
python3 scripts/verify_migration_manifest.py
```

需要 Python 3 和 PyYAML。第一条只解析 Git 跟踪配置和本轮迁移目录，检查 JSON 重复键、非有限数以及共用规划和移动策略的基础结构，不读取忽略的现场配置。未知扩展字段保留，尚未覆盖所有参数关系和设备语义。第二条继续检查硬件源码清单、模型与冻结驱动。两条命令均不启动 ROS 节点或连接设备。
