# inspection_core

这是巡检几何与任务契约的纯 Python ROS 包。它不连接 ROS、设备、仿真器或文件系统。函数和输入边界的中文说明随各模块维护。

## 当前内容

| 模块 | 职责 | 限制 |
|---|---|---|
| `viewpoints` | 将目标观测转换到基座系、从标记表面法向生成腕部相机观测位姿，按质量层级生成候选，共享先偏好距离再交替近远的距离分档，并构造固定基座视点评分键 | 输入矩阵和长度单位由调用方保证；候选是否可用仍需环境查询 |
| `kinematic_bounds` | 从 RM65 串联 URDF 得到必要可达范围，用于跳过明显无效 IK 请求 | 只是候选筛选，不证明 IK、碰撞或路径安全 |
| `station_work` | 描述站间请求、反馈和结果，并校验到站前置条件 | 调用方必须显式提供反馈新鲜度、时间源和四项有限非负容差；本包没有底盘接口实现 |
| `execution` | `execute_station_sequence` 检查目标分配、逐站计时、到站位姿和待办更新。`execute_station_targets` 按顺序复用观测、请求补探、复测、拍照和撤退 | `StationObservation` 仅封装可见目标、时间戳和不透明的帧数据。适配层负责采集、检查、重试和保存 |
| `view_search` | 共用数量和时间预算、延后视点切换、初值去重排序、关节变化与限位余量筛选、解评分 | 调用方提供时钟、首阶段上限、关节阈值、地图种子和评分参数。预排序只读数量上限，正式搜索从本阶段首次尝试开始计时 |
| `costs` | 汇总路径平移、偏航和竖直变化量 | 输出是分项距离/角度，不是实测或预测用时 |
| `joint_paths` | 按显式关节顺序整理命名位置，按最大关节步长加密向量路径，并按共线容差压缩采样点 | 不包含 RM65 关节名、限位、速度或控制器策略；路径可行性由调用方检查 |
| `mobile_candidates` | 形成目标邻域提名组、按起点排序提名组、计算站位到目标距离与尝试次序，生成几何回退提名及按输入顺序输出的静态站位姿态候选 | 结果不能代替覆盖检查、IK 和连续路径验证；去重与碰撞环境查询由调用方负责 |
| `mobile_geometry` | 平面角度折返、二维旋转、基座齐次变换和位姿误差 | 只定义坐标运算，不含底盘尺寸、限位或环境碰撞 |
| `perception_geometry` | 棋盘格与正方形标记物点、像素坐标偏差、工具偏移换算、固定基座对齐步长限幅和小幅深度滤波 | 只接收数值输入，不做图像检测、深度有效性判断或 ROS/TF 查询 |
| `calibration_geometry` | 根据已有变换样本计算标定一致性、离群误差、棋盘格角点顺序候选，并在调用方注入手眼求解器后搜索 180° 顺序歧义 | 仅用数值样本；PnP、实际手眼求解和 YAML 读写留在标定适配层 |
| `transforms` | 旋转矩阵与四元数互转 | 只使用 Python 标量，不依赖 ROS、OpenCV 或 NumPy |
| `seed_batches` | 按确定顺序组织 staged IK 的初值索引批次 | 不执行 IK，不读取运行记录或配置文件 |
| `station_order` | 使用调用方提供的相邻运动代价，搜索站内目标顺序并检查回撤边 | 运动规划与路径安全由 `edge` 调用方负责 |
| `rm4d_candidates` | 根据已加载的 RM4D 降维地图反查底盘平面候选，并查询末端位姿是否命中地图 | 地图加载、模型身份核验及碰撞/IK/路径复核仍由外层负责 |
| `candidate_ranking` | 按地图命中、几何分数、候选编号稳定排序，并按层级截取视点组 | 只整理探索顺序，不丢弃地图未命中的候选 |
| `candidate_ranking.match_current_view` | 按选定降级阶段、位置误差和姿态误差判断新测相机位姿能否复用当前视点 | 不判断 RGB-D 新鲜度或图像质量，默认容差沿用既有流程 |
| `candidate_ranking.select_alternate_centers` | 按候选投影估计分组并排序不同相机光心，选择有限数量恢复视点 | 投影估计与时限由调用方提供；函数只做空间分组、排序和去重 |
| `joint_seed_metrics` | 依据调用方提供的关节限位计算种子归一化、限位余量、排序代价、奇异性惩罚和固定基座 IK 解筛选 | 机械臂正运动学帧与限位由外层提供；对称余量函数假定六轴正限值；不执行 IK、碰撞或路径检查 |
| `mobile_planning` | 按请求/评估协议管理多站提名组、单候选评估顺序、候选预算、覆盖比较、早停、pending 目标和下一站起点；另提供视点评分排序及地图证据候选排序 | 核心不接收地图对象、仿真对象或查询回调；站位碰撞、地图加载/查询、IK、可见性和连续路径检查由适配层负责 |
| `capture_geometry` | 生成朝向目标的相机位姿、比较相机与关节拍摄反馈，并把深度图转换为固定显示范围的伪彩索引和有效掩码 | RGB-D 采集、OpenCV 色彩映射、ArUco 检测和图像写入由采集适配层负责 |

固定基座 ROS 节点的 `_pick_solution`、深度低通和 `_rot_between` 保留原方法入口，计算分别委托给 `joint_seed_metrics.pick_ik_solution`、`perception_geometry.filter_alignment_depth` 和 `viewpoints.rotation_between`。节点仍负责读取 ROS/TF 状态、调用 IK 服务和执行动作。

`joint_paths.ordered_joint_positions(names, positions, joint_order)` 仅按调用方传入的顺序重排名称/关节位置，并忽略未请求的额外名称。`dense_joint_path` 根据调用方给定的最大单关节步长插值，`turning_points` 根据共线容差压缩已有采样点。输入路径向量已按显式关节顺序排列。硬件入口与仿真预演可共用这些数值函数，RM65 名称顺序、默认 0.5° 步长和路径安全裕量仍由 `inspection_pkg.inspection_safety` 提供。`viewpoints.meets_view_standoff` 接收距离、下限和容差，不设设备默认阈值。

本轮对仍从 `inspection_pkg` 导入的脚本计算做了调用方复核，没有发现新的迁移项。OpenCV 检测/PnP、图像写入和展示、RM65 安全策略及 MoveIt 场景签名都有明确应用职责；相应的纯矩阵、图像索引、关节路径和标记点计算已经由本包提供。

配置仍由调用应用按源码/launch 参数选定后加载。本核心不探测工作区路径，不读取 JSON/YAML，也不合并共用规划默认值与仿真实验策略。当前配置加载者和覆盖顺序见工作区[配置索引](../../config/README.md)。

`joint_seed_metrics.symmetric_limit_margin_array` 供使用 NumPy 六轴数组的仿真回放、轨迹筛选和固定基座脚本共用对称限位余量公式。非对称关节限值应使用 `limit_margin`。`viewpoints.camera_pose_to_link6` 只按手眼矩阵把基座系相机目标转换为 Link6 目标；可达边界、缓存、IK、碰撞和路径检查仍属于调用方。

检测和现场预览共用 `perception_geometry.pixel_error_from_uv` 计算目标像素偏差。相机内参仍由各自调用端提供，水平/竖直目标像素分别按非负配置独立覆盖主点。

`perception_geometry.square_marker_object_points` 统一 ArUco 正方形标记的左上、右上、右下、左下三维角点模型，供检测、采集标注和仿真视觉识别调用；OpenCV 检测、PnP 及相机观测质量仍由各自适配层负责。固定基座对齐的 `_tool_offset_cmd` 继续处理深度滤波、TF 和旧返回结构，像素平移、距离修正和普通单步限幅委托给 `alignment_tool_offset`。跟踪循环的额外限幅和所有机械臂动作留在节点。

`mobile_planning.MobileStationPlanner` 管理搜索控制状态、请求顺序、覆盖选择和待办状态。`next_request()` 按原顺序请求 adapter 为一个提名组排序站位，随后一次请求一个候选评估；评估目标必须是该请求 target_order 和请求时 pending 快照的非空子集，且每个目标需有视点数据。adapter 用 `None` 表示候选环境评估失败。空覆盖、重复/未请求/已不待办目标、缺失结构字段和无效路径会抛出具体异常，planner 保持原请求以便调用方处理。合法 adapter 输出不变。核心同时管理 station budget 截断、pending 更新、组外近邻目标纳入和以底盘路径末点作为下一轮起点。`MultiStationInspection.plan_multistation(start)` 保留旧入口和增量计划写入时点。

该协议不跨越环境边界。候选站位来源/碰撞、RM4D 地图命中与排序仍由 `MobileInspection.sites` 及其 adapter 查询；多站 adapter 对每个候选依次执行避让距离、`base_leg`、场景同步、运输 Home 碰撞、目标视点/IK/连续出站路径和撤退到 Home 检查。组外待办目标仍可能覆盖，只有至少成功一个目标且撤退通过的候选才交给核心。组内是否可见、可达、碰撞安全以及路径是否连续仍由仿真应用查询。

`mobile_candidates.station_pose_candidates` 按平面候选的既有次序检查目标安全间距、观测站位几何范围和运输 Home 关节限位，并为通过的候选生成四种面向姿态。它逐条输出拒绝项或候选，便于应用在原顺序记录拒绝原因，并只对静态检查通过的位姿调用环境碰撞查询。阈值和关节限位由 profile 调用方传入，本函数不把仿真底盘碰撞模型带入核心。

`mobile_planning.station_map_query_requests` 惰性生成站位/高度/目标的法兰地图查询批次，`rank_station_candidates_from_evidence` 只接收查询命中和前伸距离数组并计算高度提示与稳定排序。RM4D 对象及查询仍由 adapter 持有。旧 `rank_station_candidates` 入口保留为兼容包装，新增调用应在 adapter 执行查询后显式传入证据。

`mobile_planning.rank_roll_candidates` 接收各视点由仿真侧计算的逐高度评分和地图命中位，按每视点最优高度评分稳定排序，并分出 top-k 与延后视点。`station_candidate_decision` 比较通过环境复核的候选覆盖数，并独立判断当前候选是否覆盖提名组。覆盖数严格增加才替换，同数保留先到者；提名组覆盖只决定是否停止当前组查询。多站纯决策搜索循环现由 `MobileStationPlanner` 管理；具体候选评估、环境查询、计划记录写入留在仿真 adapter。RM4D 种子查询、FK/位姿误差计算、配置、计时、延后视点是否恢复尝试也仍由仿真 adapter 控制。

固定基座规划用 `viewpoints.observed_marker_geometry` 将检测得到的相机系目标位置和朝向换算成基座系目标位置、当前斜距及候选生成坐标轴。相机位姿和视觉估计由 ROS 节点提供，首选距离范围和降级策略仍由节点配置。

`inspection_pkg.site_inspection_walkthrough.aim_camera_at` 和 `capture_artifacts.depth_color` 保留旧入口，分别转发到 `capture_geometry` 的数值位姿与像素索引计算。ROS 消息、OpenCV 显示、ArUco 检测和文件输出仍留在应用包。`inspection_pkg.calibration` 的一致性评估、样本筛选、棋盘格翻转和 180° 顺序歧义搜索保留原入口并委托给 `calibration_geometry`；歧义搜索由标定应用注入 OpenCV 手眼求解函数，PnP、求解器本体和标定文件读写继续属于标定应用。

`capture_geometry.compare_camera_feedback` 按核心中的显式误差阈值比较计划相机位姿、实际拍摄相机位姿和关节反馈。仿真运行与旧事后评分入口复用同一计算；真值加载、记录读取和任务是否成功仍分别由运行适配与评分器决定。

新算法放入本包前，先确认它不需 ROS message、ROS 参数、包索引、仿真真值或设备 SDK。地图文件的选择与加载由外层完成，planner 接收已打开/验证的查询对象或候选结果。JSON 配置无法写行内注释，配置字段解释放在 `config/README.md`。

旧路径 `inspection_pkg.viewpoints`、`inspection_pkg.kinematic_bounds` 和 `inspection_pkg.station_work` 继续转发到这里。新代码直接从 `inspection_core` 导入。兼容入口在所有调用者迁完前保留。

`inspection_pkg.targets.tool_offset_from_pixel_error`、`inspection_pkg.calibration.board_object_points` 及四元数函数名继续保留为兼容入口。静态 TF 节点也从 `inspection_core.transforms` 调用标量实现，避免导入会加载 OpenCV 的整个标定模块。仿真脚本 `seed_batches.py` 保留旧导入路径，移动巡检主程序直接使用核心函数。

RM65 专用关节名称、关节限位、速度上限、五度安全裕量和 MoveIt 场景签名规则仍属于执行策略，不归入通用核心。更改这些策略前需核对对应设备及验收依据。

## 离线验证

```bash
python3 scripts/inspection_sim/test_viewpoints.py
python3 scripts/inspection_sim/check_mobile_planner_protocol.py
python3 scripts/check_inspection_joint_paths_diff.py
```

上述检查只需工作区 Python、NumPy 和 SciPy，不需要加载 ROS 环境或 overlay。planner 协议检查会将当前选择过程与迁移前控制流表达式对照，覆盖无效目标评估、覆盖并列/增加、早停、预算、待办更新、下一站起点和失败语义。关节路径差分脚本对照迁移前表达式，比较核心函数与兼容入口的异常类型、返回顺序、数组 dtype 和数值。它不覆盖真实 MoveIt 轨迹或 Gazebo 执行。需要构建 ROS 工作区时，执行 `colcon build --symlink-install --base-paths src --packages-up-to inspection_pkg`。该命令不启动 ROS 节点、Gazebo 或设备。
