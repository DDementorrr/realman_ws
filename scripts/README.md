# 脚本入口索引

脚本按运行环境、输入来源和副作用查找。文件仍保留原位置，避免改路径影响既有命令和实验文档。每个新增入口都应写清运行环境、参数、是否启 ROS/设备、输出目录和退出码。历史分析代码保留其记录链接，确认无复现依赖前不删除。

## 常用入口

| 目的 | 命令 | 环境与副作用 |
|---|---|---|
| 原生工作区构建 | `bash scripts/build_workspace.sh` | 本机 ROS/Humble + Gazebo 依赖，可写 build/install/log 和 records，不启动机器人 |
| 工作区离线结构检查 | `python3 scripts/verify_unified_workspace.py` | 本机只读检查模型、包名、核心静态依赖、旧路径和记录链接 |
| Docker 源码/模型清单检查 | `python3 scripts/verify_migration_manifest.py` | 不连接 Docker、ROS 节点或硬件 |
| Docker 硬件镜像构建 | `bash scripts/docker_build.sh` | 需目标机兼容 Docker daemon 和网络，会构建镜像 |
| 实机容器交互 shell | `bash scripts/docker_run_hardware.sh SITE.yaml CAMERA.yaml` | 开放 USB 和 host network，并只读挂载参数/地图。默认不启动驱动或运动 |
| 手动启动现场机械臂/相机栈 | 设置 `REALMAN_SITE_DRIVER_PARAMS` 和 `REALMAN_SITE_CAMERA_PARAMS` 后运行 `bash scripts/start_hardware_stack_udp.sh` | 缺少本地文件时退出。只读取目标机显式提供的配置 |
| 单独启动相机 | 设置 `REALMAN_SITE_CAMERA_PARAMS` 后运行 `bash tools/start_d455_manual.sh` | 使用拓展坞本地相机 YAML，不回退到仓库模板 |
| 单站移动巡检完整流程 | `bash scripts/inspection_sim/run_mobile_single_station.sh case1 [EXPERIMENT_NAME [MAP_DATA [IK_CONFIG]]]` | 自动按实验名和分钟时间戳创建 `records/` 目录，启动 Gazebo/RViz、运行并评分。默认使用 `mobile_inspection_baseline.json` |
| 多站移动巡检完整流程 | `bash scripts/inspection_sim/run_mobile_multistation_auto.sh SCENE_DIR [EXPERIMENT_NAME [MAP_DATA [IK_CONFIG]]]` | 从场景标识图数量读取目标数，自动创建记录目录，启动 Gazebo/MoveIt、运行和评分。失败时保留任务、评分和退出码 |
| 多域场景集生成与检查 | `bash scripts/inspection_sim/prepare_mobile_multidomain_scenes.sh [EXPERIMENT_NAME [SEED_OFFSET]]` | 按实验名和分钟时间戳创建 `records/` 目录，生成四组经几何检查的场景并打印场景集路径，不启动仿真 |
| 移动多站仿真低层入口 | `bash scripts/inspection_sim/run_mobile_multistation.sh SCENE_DIR EXPECTED_COUNT NEW_OUTPUT [MAP_DATA [IK_CONFIG [MODE]]]` | 加载本机仿真环境，在 ROS domain 86 启动 Gazebo 和 MoveIt。输出目录须不存在，生成 `launch.log`、`task.log`、`exit_code` 和 `run/`。退出码沿用任务进程结果 |
| 移动仿真离线评分 | `python3 scripts/inspection_sim/score_mobile_multistation.py SCENE_DIR OUTPUT_DIR` | 需要 NumPy。仅读场景真值和完整多站仿真输出，向标准输出打印 JSON，评分通过返回 0，评分未通过返回 2 |
| 多站记录离线预演 | `python3 scripts/inspection_sim/preview_station_work.py OUTPUT_DIR/run` | 需要至少两站记录。抽查前两站的交接及机械臂路径，使用模拟反馈检查故障。另按计划回放各站复测、拍摄和撤退顺序。检查 JSON 中的 `recorded_station_targets.verified` 和 `reason`，旧记录可能仅支持抽查 |
| 单站记录后处理 | `python3 scripts/inspection_sim/analyze.py --run RUN_DIR --truth TRUTH.json` | 需要 `observed_targets.json`、`events.jsonl`、`comparison.csv`、模式图像和真值文件。会在同一 `RUN_DIR` 写入 `acceptance.json`、`comparison_summary.json`、`comparison.png` 和 `photos_montage.png`。保留原始记录时，先复制整个运行目录并对副本执行 |
| 离线视觉目标搜索基准 | `python3 scripts/benchmark_inspection_search_offline.py RECORD_DIR --output NEW_OUTPUT` | 需要 ROS domain 87 中已运行的规划服务；读取录制图像/模型，发送 IK 与规划请求但不执行机械臂动作。输出目录必须不存在，脚本创建并写入目标快照、候选结果与 summary |
| 地图生成/索引 | `python3 scripts/reachability/run.py --config config/reachability/controller_rm65_1p5m.json --out NEW_MAP sample` | 离线采样，写入指定的新地图目录，计算开销较大 |
| 初值批次记录复核 | `python3 scripts/inspection_sim/audit_seed_rescues.py records/mobile-rm4d-ik-attribution-20261203-txyYeo` | 读取已有两轮 JSONL 请求，打印反事实初值顺序统计，不调用 ROS/IK，不写记录 |
| 多组规划结果分析 | `python3 scripts/inspection_sim/analyze_planner_groups.py --groups-root GROUPS_ROOT --output NEW_DIR` | 输入不完整时不能复现历史分析。当前默认 `records/planner-groups-20261114`、硬编码 seed 20261112 输入 `records/planner-comparison-20261114` 及两个硬件输入 `records/hardware-inspection-20261113-{190613,202104}` 均缺失。即使提供新 `GROUPS_ROOT`，仍需脚本要求的 seed 15/16 benchmark 输入、`visual_run`、truth、summary 和计划记录。输出目录会在输入校验前创建，输入不齐可能留下空目录；运行前应核对全部引用并指定全新输出目录 |

日常单站和多站任务使用上表自动入口，默认地图为 `data/reachability/mobile-rm65-20261118`，默认 SR 配置为 `config/experiments/simulation/mobile_inspection_baseline.json`。单站 `case1` 至 `case4` 自动生成对应场景。多站入口接收已生成的 `SCENE_DIR`，自动读取其中 `id*.png` 数量作为目标数。实验名、地图目录和配置 JSON 都可省略，需自定义时按顺序追加。

`run_mobile_multistation.sh` 保留低层入口，供只扫描或手动控制输出目录的研究流程使用。它从 `SCENE_DIR` 读取 `scene.sdf` 和 `collision_map.json`，`EXPECTED_COUNT` 填场景目标数。默认地图为 `data/reachability/mobile-rm65-20261118`，默认配置为 `mobile_inspection_baseline.json`。第六个参数 `MODE` 可填 `--multi-station`（默认）或 `--scan-only`（只做原点扫描）。

多站 shell 会先切到工作区根目录，因此相对地图/IK 配置参数按根目录解析，并将所选策略 JSON 传入 `--optimization-config`。直接调用 `run_mobile_inspection.py` 时，该参数缺省为源码根目录下的 baseline，相对显式路径则按当前工作目录解析。planner ID 随后固定从 `config/planning/inspection_planning.json` 加载，不由 IK 策略 JSON 或 Python CLI 覆盖。速度来自 `--speed-percent`，Link1 扫描配置可在该阶段临时覆盖速度。固定基座仿真 `run_inspection.py` 的 `--planner-id` 命令行参数覆盖共用 JSON 默认，硬件 V2 的 `--planner-id` 和 `--planning-time` 命令行参数也覆盖共用 JSON。硬件 V2 的共用 JSON 路径会先按源码根查找，再从 ament 包前缀回推当前工作区；普通 install 回退逻辑经过静态路径核对，本轮未构建普通 install。

多站评分器从同一 `SCENE_DIR` 读取 `truth_scoring_only.json`，再从 `OUTPUT_DIR` 读取 `exit_code`、`run/` 中的计划、执行、事件和拍摄证据。需要保存评分时可重定向标准输出。四个现有场景、目标数和调用示例见[移动巡检离线接口与部署核对](../docs/guide/2026-12-04-移动巡检离线接口与部署核对.md#当前多站仿真与离线评分)。单站 `analyze.py` 会写回输入目录，保留原始记录时先对新副本分析。

多站仿真应用位于 `inspection_sim/mobile_multistation.py` 和 `run_mobile_inspection.py`。Gazebo 底盘 backend 单独放在 `inspection_sim/gazebo_station_backend.py`，通过共用 `inspection_core.station_work` 契约提供仿真反馈。到站容差、反馈时效和初始关节姿态由 `inspection_sim/simulation_profile.py` 从[仿真配置](../config/profiles/simulation/inspection.json)读取。`inspection_core.mobile_planning.MobileStationPlanner` 管理搜索控制状态、提名组和单候选请求顺序、station budget 截断、覆盖数严格增加时替换 best、提名组覆盖早停、pending 更新和下一轮起点。`inspection_core.execution.execute_station_sequence` 管理任务级站位执行顺序、报告状态、逐站计时及失败后记录写入。`plan_multistation(start)` 兼容入口逐次响应核心请求，保留计划记录的初始写入和每站增量写入。

仿真适配层仍负责 `MobileInspection.sites` 的候选生成、碰撞、RM4D 地图查询和排序，以及每个候选的避让距离、`base_leg`、场景同步、transport Home 碰撞、视点/IK/连续路径与撤退到 Home 查询。只有至少完成一个目标且撤退检查通过的评估才交回核心。核心不接收地图对象、ROS/Gazebo/MoveIt 或仿真记录。逐站 `execute_station` 动作、Gazebo 底盘和机械臂路径查询、运行记录写入也仍由仿真应用/backend 提供。`inspection_core.mobile_candidates` 仍提供目标距离和尝试顺序、站位几何候选等纯数据计算。`station_map_query_requests` 惰性生成地图查询批次；适配层调用 `forward_hits` 后把地图证据交回核心排序。`rank_roll_candidates` 对仿真侧计算的视点评分稳定排序。`inspection_core.capture_geometry` 判断拍摄反馈匹配，评分真值由评分阶段读取。视觉恢复投影和时间预算也仍由仿真侧处理。

硬件巡检的 MoveIt 轨迹处理使用 `inspection_core.joint_paths` 按 `NAMES` 排序关节数据并压缩转折点。`preview_station_work.py` 直接导入核心的转折点压缩函数，输入记录中的路径已经按关节顺序排列，预演不重新排序关节名称。`inspection_pkg.inspection_safety` 保留兼容入口供旧调用使用。`NAMES`、默认 0.5° 插值步长、5° 限位裕量、限位范围、速度门槛、扰动探针和场景签名仍属于硬件策略，不进入核心。视点最小斜距函数由 `inspection_core.viewpoints` 计算，旧 app 入口继续传原来的阈值和容差。

`inspection_sim/compare_station_orders.py` 的 ROS/MoveIt 环境与核心算法导入延迟到对应运行函数，因而 `--help` 不要求先加载仿真 overlay；实际轨迹比较仍须在工作区仿真环境中执行。

移动巡检的 staged IK 初值批次算法位于 `inspection_core.seed_batches`。旧仿真导入路径 `inspection_sim/seed_batches.py` 保留转发，运行器直接调用核心函数。固定基座对齐中的 IK 数值解筛选、像素偏差、深度平滑、工具系位移与距离修正、目标坐标转换、向量最小旋转、视点评分和候选距离分档顺序也委托给 `inspection_core`，旧节点入口仍保留。棋盘格/ArUco 物点几何及现场拍摄的相机瞄准、深度显示索引计算也由核心提供，OpenCV检测、渲染与文件写入留在适配包。

固定基座对齐和仿真关节回放共用 `inspection_core.joint_seed_metrics.symmetric_limit_margin_array` 计算对称关节限位余量。该规则适用于六轴对称正限值输入，不能替代上下限不对称时使用的 `limit_margin`。排序、回放和轨迹比较入口保留原有拒绝门槛与 ROS/MoveIt 查询。

冻结候选池用 [candidate_pool_writer.py](inspection_sim/candidate_pool_writer.py) 写入，用 [candidate_pool.py](inspection_sim/candidate_pool.py) 流式读取和筛选。需要仿真服务的回放集中在 [candidate_pool_replay.py](inspection_sim/candidate_pool_replay.py)。[mobile_experiment_report.py](inspection_sim/mobile_experiment_report.py) 汇总行程、候选计数、IK 请求和实验来源。原有命令及记录格式保留。

`inspection_core.view_search` 提供搜索预算、初值排序和关节门槛计算。在线搜索、候选池回放、站内顺序比较及 IK 回放读取同一份仿真门槛。共用的 `execute_station_targets` 组织站内目标顺序，`mobile_multistation.py` 提供真实仿真帧、复测一致性检查、拍摄重试、运动和写盘回调。

## 目录和职责

| 位置 | 内容 | 常见入口 |
|---|---|---|
| `inspection_sim/` | Gazebo 启动、场景、移动巡检、评分、回放、种子矩阵和一次性仿真分析 | `run_mobile_single_station.sh`、`run_mobile_multistation_auto.sh`、`prepare_multidomain_scenes.py` |
| `reachability/` | RM4D/SDK 地图采样、索引、模型与流水线检查 | `run.py`、`validate_model.py`、`validate_sdk.py` |
| 顶层 `build_*`、`setup_*`、`install_*` | 本机依赖构建或安装。部分安装脚本会更改系统包，不属于只读检查 | 先阅读脚本说明并确认操作系统 |
| 顶层 `check_*`、`diagnose_*`、`verify_*` | 工作区、相机、驱动、模型和运行时检查，副作用由各脚本注释说明 | 运行前阅读脚本头部和帮助 |
| 顶层 `analyze_*`、`benchmark_*`、`plot_*`、`review_*`、`summarize_*` | 记录分析、离线规划基准和报告生成 | 固定输入记录，输出到新目录 |
| `tools/` | 现场调试、可视化、SDK探针和小范围操作工具。`tools/COLCON_IGNORE` 使其不进入常规 colcon 包发现 | 先区分 readonly、plan-only、small-motion、motion |

`tools/test_joint_demo.py` 使用 fake socket 检查 TCP 协议解析，不连接机器人；可从工作区根目录运行 `python3 tools/test_joint_demo.py`。`tools/probe_d435_sdk.cpp` 是构建脚本编译的 D435 USB 2.0 诊断探针，当前源码仍固定设备序列号 `109622071827`，运行前必须核对目标相机。它对应历史诊断报告，暂时保留，后续应评估改为显式传入设备标识。

## 检查脚本的运行等级

| 等级 | 常见类型 | 运行前确认 |
|---|---|---|
| 文件只读 | JSON/YAML、散列、模型来源和记录 schema 检查 | 输入路径是否指向预期版本 |
| 纯离线计算 | 几何、地图检索、候选和评分回归 | 是否会生成文件，输出是否为新路径 |
| ROS 仿真 | Gazebo/MoveIt 启动、仿真回放和模拟传感器 | `REALMAN_ENV_PROFILE=simulation`、ROS domain 和隔离分区 |
| ROS 现场只读 | 连接驱动/相机、读取关节或反馈 | 设备地址与启动的节点。检查程序名带 offline 不代表不会连接 ROS |
| 现场运动 | small motion、示教、目标发布和自动巡检 | 现场操作授权、规划/限位/碰撞、停机方式和当前状态 |

几个脚本在命名上带 `test` 或 `verify`，但需要 ROS 服务或已启动 MoveIt。例如 `test_hardware_inspection_offline.py` 要连接 domain 87 中的规划服务，且不会启动栈；`test_reachability_paths.py` 会请求 MoveIt 规划。离线属性不由文件名前缀决定。相机/驱动 `verify_*` 也可能直接读取现场设备。

## 易混淆的检查入口

| 入口 | 实际行为 | 运行边界 |
|---|---|---|
| `scripts/diagnose_driver.sh` | 在 ROS domain 43 启动 RM 驱动，使用 `REALMAN_SITE_TCP_ONLY_PARAMS` 提供的 TCP-only 诊断文件 | 会连接驱动和机械臂网络。当前 UDP 栈入口见 `start_hardware_stack_udp.sh` |
| `scripts/verify_unified_model_runtime.py` | 查询 ROS/MoveIt 状态；传入 `--execute-sim` 时会通过仿真控制器执行小角度往返 | 仅在 `source_sim_env.sh` 配置的仿真域使用 |
| `scripts/verify_visual_box_runtime.py` | 检查隔离的视觉盒仿真，并包含小幅仿真规划动作 | 需要 Gazebo 反馈，不能用来确认现场控制器状态 |
| `scripts/inspection_sim/benchmark_planners.py --execute` | 对已保存候选请求 MoveIt 规划，并在 Gazebo 控制器执行轨迹 | 仅仿真运动；`run_planner_groups.sh` 会传入 `--execute` 并创建多组记录 |
| `scripts/publish_current_panel_goal.py` | 将面板当前位姿写入预览目标话题 | 只供仿真面板预览，代码不调用执行 API |
| `scripts/recheck_recorded_inspection_preview.py` | 连接规划节点，按录制候选重新规划并发布预览标记 | 输出为只读预览记录，不能视为新的视觉识别或执行结果 |

## 现有回归与验收脚本

- 不依赖 ROS 的视点退化顺序回归位于 `inspection_sim/test_viewpoints.py`，直接从 `src/inspection_core` 导入。
- 迁移前关节路径表达式与核心及兼容入口的离线差分由 `python3 scripts/check_inspection_joint_paths_diff.py` 执行；它检查名称重排、0.5° 加密、空路径、共线/转折/反向及容差边界，不启动 ROS。
- 多站搜索控制状态协议及迁移前循环差分由 `python3 scripts/inspection_sim/check_mobile_planner_protocol.py` 离线检查；只用合成观测和 adapter 替身，不启动 ROS/Gazebo/MoveIt。
- 多域评分失败行为由 `inspection_sim/test_origin_domain_coverage.py` 检查。
- `test_inspection_safety.py` 检查实机命令门控、路径和限速纯函数。
- `test_inspection_flow.py` 使用 ROS 消息/节点类型和 mock，属于软件集成回归，不启动 Gazebo 实例。
- `benchmark_inspection_search_offline.py` 的 “offline” 指不执行机器人动作；它仍连接 ROS domain 87 的 MoveIt/IK 规划服务。
- `test_hardware_inspection_offline.py` 与 `test_reachability_paths.py` 依赖外部运行中的 MoveIt 服务。它们是 plan-only 检查，不会因此成为纯 Python 离线测试。
- `reachability/test_pipeline.py` 会启动/恢复地图服务进程并在临时目录写文件。
- `test_reachability_paths.py` 与 `test_hardware_inspection_offline.py` 的输入应指向显式只读状态；不要使用真实驱动节点或运动发布器。

移除了 `build_moveit_shutdown_fix.sh`。该脚本只检查并打印信息，实际环境变量已由 `source_build_deps.sh` 设置，源码、文档和运行入口均没有调用它。其余候选脚本仍承担不同检查、硬件入口或历史记录分析，暂不删除。后续每次归档应先查找 README、launch、CI、实验记录和外部命令引用。

旧版 CTM2F110 Gazebo mimic-TF 验证脚本 `verify_gripper_feedback_tf.py` 已迁入 `/home/ww/realman_ws-archive/scripts/` 并按原字节保留。它检查旧 F110 的联动关节反馈，当前 F120 固定碰撞模型不提供该联动关节；现有代码、指南和运行入口中未发现调用。归档映射和散列记录见归档目录的 `移出清单.tsv` 与 `已清理日志.txt`。

旧现场综合检查脚本 `verify_hardware_site.sh` 也已原样归档。它仅在 2026-11-13 准备报告中被列名，未被源码、launch 或当前指南调用。脚本对多数单项检查失败仍返回成功，并写固定 `/tmp` 文件，因此不作为当前现场检查入口。机械臂与相机检查分别使用上方列出的专用入口。
