# inspection_pkg 巡检 ROS 包

`inspection_pkg` 提供 ROS 2 节点、MoveIt/TF/RGB-D 接口和固定基座巡检入口。与环境无关的视点几何、RM4D 候选换算、多站纯决策状态和站间数据契约归 `inspection_core` 所有；Gazebo 多站查询及执行留在 `scripts/inspection_sim/`。本包当前没有 A2-W 底盘控制 backend。

## 当前入口

| 入口 | 用途 | 边界 |
|---|---|---|
| `align_node` | 视觉目标、MoveIt 候选规划和规划记录 | 需要 ROS/MoveIt 服务；本身不代表实机执行通过 |
| `vision_node` | 独立图像采集和目标识别服务 | 需要相机图像与相机内参；旧 `task_node` 使用的接口，巡检主流程由 `align_node` 处理观测 |
| `task_node` | 旧的一次性固定点位任务状态机 | 仍注册为 ROS 命令入口，按需手动运行；不属于移动多站巡检调度 |
| `record_waypoint` | 记录、重载和管理机械臂点位表 | 通过 `waypoints_store` 读写点位文件；可能修改用户点位数据 |
| `calib_node` | 棋盘格手眼标定与静态 TF 发布 | 订阅相机/TF，采样流程可请求机械臂动作并写标定数据 |
| `tf_from_calibration` | 从标定文件发布静态 TF | 读取显式或默认标定文件；不启动 OpenCV 标定流程 |
| `hardware_auto_inspection_v2` | 固定基座实机巡检，离散四档相机光轴 Roll | 执行需要现场人工确认；`--preview` 只生成规划预览 |
| `hardware_auto_inspection_v2_continuous` | 固定基座实机巡检，连续角度选点 | 使用同一固定基座流程，执行需要现场人工确认 |
| `site_inspection_walkthrough` | 通过 RViz OperatorPanel 发布目标预览和过程记录 | 只发布预览目标，不发送机械臂运动消息 |
| `arm_node` | 机械臂 ROS 控制接口 | 仿真走 FollowJointTrajectory，实机走已有 RM 驱动接口 |

旧模块 `hardware_auto_inspection.py` 使用不同的 FollowJointTrajectory 调用方式，且没有注册为 console entry。保留源码供历史流程追溯，当前固定基座入口使用 v2 与连续角版本。

未被当前流程导入的早期 `DiscreteWrist` IK 类已归档。当前四档相机 Roll 由 `inspection_core.viewpoints` 提供候选，并由现有 MoveIt 流程完成路径规划。

## 配置和运行数据

- 包内 `config/waypoints.yaml`、`calibration_poses.yaml` 和 `site_markers_base_provisional.yaml` 由本包管理。点位写入位置由 `waypoints_store.py` 根据源码链接安装或普通安装选择。
- 共用规划默认值位于工作区 `config/planning/inspection_planning.json`。硬件 V2 先找源码树配置，普通安装时按 `inspection_pkg` ament prefix 回到工作区根目录；源码和 Docker symlink-install 走源码路径。CLI 的 planner 与 planning-time 参数覆盖 JSON 值。现场相机和机械臂 YAML 位于 `config/profiles/hardware/`，它们是人工复制模板，不会自动加载，不能当作已确认现场配置。
- 规划 JSON 只有硬件 V2 使用 `planner_id` 与 `planning_time_s`；缺文件时程序默认 RRTConnect 和 2 秒。`config/profiles/hardware/` 里的 YAML 不会被 V2 自动读取，现场驱动/相机启动器只读取环境变量指定的本机 YAML。
- 实机入口的命令、副作用与现场前置条件见[自动巡检与可选测试预览指南](../../docs/guide/2026-11-30-RM65B实机自动巡检预览与执行.md)。包外配置归属和兼容链接见[配置索引](../../config/README.md)。
- 仿真运行入口与评分流程见[脚本索引](../../scripts/README.md)及[移动基座巡检仿真指南](../../docs/guide/2026-11-30-RM65B移动基座巡检仿真.md)。仿真评分结果不构成实机运行证据。

## 架构和验证边界

纯逻辑从 `inspection_core` 导入。ROS 消息、设备通讯、MoveIt 服务和运行记录留在本包或对应适配层。固定基座 `align_node` 的数值 IK 解筛选、深度低通、最小旋转、手眼矩阵换算、视点斜距判断和搜索阶段/评分规则已委托给核心函数，原节点方法仍保留以兼容现有调用。硬件巡检用 `joint_paths.ordered_joint_positions` 和 `turning_points` 按 RM65 顺序处理 MoveIt 返回的关节路径；`inspection_safety.ordered`、`dense_path` 和 `turning_points` 保留默认参数与旧调用形式并转发到核心。多站仿真流程的搜索控制状态、请求顺序、覆盖选择、pending 状态和提名组排序，以及任务级执行顺序/报告状态、站位到目标距离/尝试次序及拍摄反馈数值匹配也已迁入核心。候选站位环境查询、Gazebo 场景碰撞、MoveIt 查询、逐站 `execute_station` 动作和运行记录仍由仿真应用/backend 提供。`MARGIN`、RM65 关节名称/限位、速度上限、`probes`、速度门控和 MoveIt 场景签名继续由本包定义。仿真应用直接从 `inspection_core.capture_geometry` 导入反馈匹配函数，不再依赖事后评分脚本。

本轮复查脚本对本包的剩余导入，没有发现值得新增迁移的纯计算。预演只使用 RM65 安全常量和明确为 unsupported 的 A2-W backend 标记；图像/标记检测使用 OpenCV/PnP，记录入口还负责图像与 NPY 文件写入。这些行为依赖设备策略或应用副作用，继续留在本包/适配层。

像素偏差计算与换算、棋盘点阵和正方形标记物点生成、对齐深度滤波与固定基座工具步长计算由 `inspection_core.perception_geometry` 提供，`inspection_pkg.targets` 保留旧工具偏移入口。`align_node._tool_offset_cmd` 保留 ROS 深度滤波、TF 查询和原返回结构，纯数值偏移与普通单步限幅委托给核心；跟踪模式额外限幅及执行仍在节点。固定基座 IK 解的限位筛选由 `inspection_core.joint_seed_metrics` 承担，节点继续提供现场参数与 IK 结果。向量间最小旋转、观测目标的基座系几何换算、候选距离分档顺序和视点评分键由 `inspection_core.viewpoints` 提供，节点仍控制搜索预算、IK 调用及首解档位策略。纯四元数转换由 `inspection_core.transforms` 提供，避免静态 TF 节点导入 OpenCV 标定模块。手动拍摄流程的瞄准相机位姿和深度显示数据计算由 `inspection_core.capture_geometry` 提供，图像转换、ArUco 检测和存盘留在本包。标定样本一致性计算、离群筛选、棋盘格翻转及 180° 顺序歧义搜索由 `inspection_core.calibration_geometry` 提供；旧 `resolve_ambiguity` 入口保持兼容，并将 OpenCV 手眼求解器注入核心搜索。图像检测、PnP、手眼求解本体和标定文件读写仍位于标定应用。多站视觉恢复的纯候选分组、排序和光心去重也由核心完成，OpenCV 投影估计由仿真适配传入。

静态结构、配置和硬件镜像输入由 `scripts/verify_unified_workspace.py` 与 `scripts/verify_migration_manifest.py` 检查。它们不启动 Gazebo、构建 Docker 镜像、连接现场设备或验证实机动作。
