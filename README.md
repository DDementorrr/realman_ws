# RM65 多视点移动巡检工作区

本工作区面向 RM65 多视点选取与移动底盘协同巡检，包含 Gazebo 移动多站仿真流程、固定基座实机巡检入口、RealSense RGB-D、MoveIt 规划和腕部视点选择。移动多站实机底盘 backend 仍待补齐。抓放规划与执行已归档到工作区外；保留的 F120 只作为机器人碰撞模型。

仿真和实机共用模型、巡检任务数据格式与规划规则，执行后端和运行环境分开。Ubuntu 22.04 + ROS 2 Humble 的开发机原生构建和运行 Gazebo Harmonic 仿真，不需要 Docker。Docker 仅用于四足拓展坞上的实机环境，根目录 `Dockerfile` 只构建 RM65B、MoveIt、RealSense 与实机工作包，不安装 Gazebo 或复制仿真工作包。

## 工程组成与边界

| 路径 | 用途 | 实机迁移方式 |
|---|---|---|
| `src/realman_rm65/rm_description` | 持久化 RM65B 校准模型 | 共用，需确认拓展坞现场模型身份 |
| `src/realman_rm65/rm_driver`、`rm_control`、`rm_ros_interfaces` | RM65 驱动、控制和消息 | Docker 构建输入，驱动包保持冻结基线 |
| `src/realman_rm65/robot_realman_moveit_config`、`src/inspection_core`、`src/inspection_pkg` | MoveIt 配置、多站搜索控制/执行顺序核心、巡检 ROS 节点 | Docker 构建输入；候选环境查询留在仿真侧，实机底盘 backend 尚未实现 |
| `src/realsense-ros`、`src/ros2_adapters/rm65b_deployment_adapter` | 相机和部署接口契约 | Docker 选取相机驱动、消息和描述，不带 Gazebo 专用接口契约包 |
| `src/ros2_adapters/rm65b_hardware_bringup` | 实机启动入口 | 当前转接机械臂硬件 launch，不含多站底盘 backend |
| `scripts/inspection_sim`、`robot_gazebo`、仿真 bringup 和实验脚本 | Gazebo 场景、多站仿真与评分 | 留在同一个 Git 工作区，硬件镜像不复制、不构建 |
| `data/reachability` | 带校验和的历史仿真图与控制器图 | Git 跟踪；运行容器时只读挂载，控制器图当前尚未接入硬件启动逻辑 |
| `records`、现场 YAML、构建目录、虚拟环境、SDK 缓存和嵌套仓库 | 本机数据或现场状态 | 被忽略或排除，不作为 Git 迁移内容 |

实机分支保留完整工程的 Git 跟踪内容，以便实机与仿真继续共用规则和模型。分支不会缩小 clone。硬件镜像通过 Dockerfile 的显式源码输入和 colcon 包选择隔离运行依赖。拓展坞应 clone 已提交的 `hardware/mobile-multistation`，不要打包复制开发机整个目录。

修改入口见[架构整理与接续计划](docs/architecture/2026-12-18-巡检架构整理与接续计划.md)。算法与执行顺序放在 [inspection_core](src/inspection_core/README.md)，仿真查询、动作和实验记录放在 [inspection_sim](scripts/README.md)，固定基座实机流程与 ROS 节点放在 [inspection_pkg](src/inspection_pkg/README.md)。实机移动底盘 backend 尚未接入。调整参数先查[配置索引](config/README.md)。历次迁移证据见[工作区架构核查](docs/architecture/2026-12-17-工作区架构现状核查.md)和[分阶段整理记录](docs/architecture/2026-12-14-工作区架构审查与分阶段整理.md)。

规划 JSON 的实际字段读取者和覆盖顺序列于[配置入口与清单](config/README.md)。硬件 YAML 模板不自动装载，需显式提供拓展坞本地文件。

纯巡检几何、必要可达性筛选、参数化关节路径数值处理与站间任务契约已移入 [`inspection_core`](src/inspection_core/README.md)，包括固定基座对齐中的数值筛选、多站候选提名排序、站位静态几何筛选、站位姿态生成、站位地图证据排序、站内视点评分排序、站位目标尝试次序、多站请求/响应状态、候选覆盖决策、关节名称排序、路径加密/共线压缩和拍摄反馈匹配。核心管理提名组、单候选评估顺序、预算截断、覆盖选择、pending 和下一站起点。地图对象及 RM4D 查询、Gazebo 碰撞、MoveIt IK、连续路径规划和执行仍由仿真应用提供。硬件巡检和仿真预演共用核心关节向量计算，RM65 关节顺序由调用方传入；五度裕量、速度上限和 MoveIt 场景规则仍在 `inspection_pkg`。旧 Python import、`plan_multistation(start)` 与节点方法保留兼容入口。采集包的图像数值预处理也由核心提供，OpenCV 检测与文件存储仍在应用包。冻结候选池的记录读取和筛选单列为仿真数据模块，离线回放不再导入 ROS 运行器。视觉恢复中的候选分组排序也归核心管理，投影计算仍由仿真适配提供。常用构建、仿真、检查和现场脚本按副作用分类见[脚本入口索引](scripts/README.md)。

规划配置的实际加载者、字段覆盖顺序、源码/安装路径边界和未确认用途见[配置入口与所有权](config/README.md)。配置文件存在本身不代表对应模式已经运行验证。

## 原生环境构建

本机仿真使用 Ubuntu 22.04、ROS 2 Humble、Gazebo Harmonic。先安装系统 ROS/Gazebo 依赖，再执行：

```bash
cd ~/realman_ws
bash scripts/build_workspace.sh
python3 scripts/verify_migration_manifest.py
python3 scripts/verify_unified_workspace.py
bash scripts/verify_environment.sh
```

单独查看模型时，在仿真终端运行以下命令。看完按 Ctrl-C 退出，再启动巡检。

```bash
source scripts/source_sim_env.sh
ros2 launch manipulation_bringup visual_box.launch.py
```

## 移动巡检仿真

在工作区根目录启动。两个入口都会自动创建 `records/实验名-单站或多站-日期时分/`，启动 Gazebo/MoveIt、运行任务并评分。配置和地图默认使用 SR 基线与旧 RM4D 地图，只有需要自定义时才传入覆盖参数。同名实验若在同一分钟重复启动，会自动在目录名后追加序号。

单站入口打开 Gazebo 和 RViz，`case1` 至 `case4` 使用四组既有单墙场景。默认单站 SR 基线会执行连续扫描并复用合格复测帧。

```bash
bash scripts/inspection_sim/run_mobile_single_station.sh case1
```

需要自定义实验名、地图或策略时，依次追加参数。

```bash
bash scripts/inspection_sim/run_mobile_single_station.sh case4 low-obstacle-test data/reachability/mobile-rm65-1p5m-20261120 config/experiments/simulation/mobile_ik_staged.json
```

先自动生成并检查一组新的多域场景。默认 seed offset 为 100，会生成 `domains2-seed3201`、`domains2-seed3202`、`domains3-seed3203` 和 `domains3-seed3204`，并打印场景集路径。

```bash
scenes="$(bash scripts/inspection_sim/prepare_mobile_multidomain_scenes.sh recovery 100)"
```

多站入口接收这一步生成的 `SCENE_DIR`，根据其中的标识图数量读取目标数，自动启动全流程并评分。默认运行无界面仿真。

```bash
bash scripts/inspection_sim/run_mobile_multistation_auto.sh "$scenes/domains3-seed3203/scene" multi-seed3203
```

视觉恢复对比使用同一组修复后的场景和相同地图，分别运行 SR 基线与恢复策略。对 3201–3204 四个场景各执行一次基线和一次恢复，共八轮。恢复策略在原点扫描阶段补扫，并在到站时尝试换光心。不要只用 3104 作为恢复效果结论。

```bash
for scene in "$scenes"/domains*/scene; do
  name="$(basename "$(dirname "$scene")")"
  bash scripts/inspection_sim/run_mobile_multistation_auto.sh "$scene" "$name-sr"
  bash scripts/inspection_sim/run_mobile_multistation_auto.sh "$scene" "$name-recovery" \
    data/reachability/mobile-rm65-20261118 \
    config/experiments/simulation/mobile_inspection_recovery.json
done
```

每轮记录都会保存输入场景和配置散列、策略快照、任务日志、任务与评分退出码及评分结果。总退出码为任务或评分失败时的非零值，失败记录仍保留。原始深度默认保留关键帧，需逐帧复算时设置 `INSPECTION_DEPTH_RECORDING=all`。多站计划、逐站执行、照片和视觉恢复触发情况见每轮目录中的 `task/run/`、`score.json` 和 `session.json`。[深度记录规则](docs/build-reports/2026-12-09-巡检实验原始深度记录精简.md)

常用入口不展开研究消融配置。地图对照、IK 策略和分阶段视觉恢复的历史复现见[视觉漏检与恢复实验](docs/experiments/2026-12-04-多站巡检视觉漏检与恢复验证.md)、[移动基座巡检指南](docs/guide/2026-11-30-RM65B移动基座巡检仿真.md)及[脚本入口索引](scripts/README.md)。低层参数完整形式保留在 `run_mobile_multistation.sh` 和 `run_mobile_inspection.py`。

## 四足拓展坞实机容器

Docker 仅用于实机目标机，本机仿真按前面的原生流程运行。先将 `hardware/mobile-multistation` 固定提交 clone 到拓展坞，并在拓展坞本机架构构建镜像。需要 Docker Engine、互联网访问、Ubuntu 22.04 和 ROS 2 Humble 基础镜像：

```bash
bash scripts/docker_build.sh
```

镜像不含 Gazebo、仿真启动包、部署仿真桥或仿真实验脚本。构建只选取 RM65 驱动、校准模型、实机 MoveIt 配置、RealSense、实机巡检包和 `rm65b_hardware_bringup`。硬件参数文件从目标机只读挂载，地图也在运行时从 Git 工作区只读挂载，不写入镜像。

地图资产说明、用途和 SHA256 验证见 [`data/reachability/README.md`](data/reachability/README.md)。当前仿真多站基线仍用旧的 6 万样本地图；150 万样本控制器地图作为实机候选筛选资产，加载后仍需要模型匹配、逆解、限位、碰撞和连续路径复核。

启动硬件容器只会打开环境 shell，不会自动启动驱动、相机或运动：

```bash
bash scripts/docker_run_hardware.sh \
  /path/to/site-feedback.yaml /path/to/camera.yaml
# 在容器内可先启动规划与反馈入口，驱动和运动参数默认关闭。
ros2 launch rm65b_hardware_bringup hardware.launch.py use_rviz:=false
```

容器内参数路径分别是 `/run/realman/site-feedback.yaml` 和 `/run/realman/camera.yaml`。地图路径通过 `REALMAN_REACHABILITY_MAP=/run/realman/reachability-map` 提供。记录写入拓展坞工作区 `records/`。实机指南见 [实机工作区迁移与 Docker 部署](docs/guide/2026-12-14-实机工作区迁移与Docker部署.md) 和 [实机巡检入口](README_HARDWARE_INSPECTION.md)。镜像需在目标架构构建。本次开发机没有 Docker，因此没有在本机执行 Docker build。

## 实机入口与 MoveIt 关闭修复

原生环境从新终端载入 `source source_hardware_env.sh`；容器内则先载入相同脚本。规划/反馈入口默认不启动驱动和运动：

```bash
ros2 launch rm65b_hardware_bringup hardware.launch.py
```

运行 `scripts/source_build_deps.sh` 后，两种 MoveIt launch 会只对 `move_group` 设置 `LD_PRELOAD`，让 `moveit_simple_controller_manager` 在进程退出前保持加载。该设置用于规避 Humble MoveIt 2.5.10 退出时插件卸载与 ROS 回调组销毁次序导致的段错误；RViz、Gazebo 和其他 ROS 进程不继承此预加载项。

## 当前文档

统一工作区、模型、相机和实机/仿真职责见 [文档索引](docs/README.md)。新增指南使用创建日期前缀，既有指南的文件名保持稳定并同步维护链接。工作区主线与接口划分见 [架构指南](docs/guide/2026-11-30-工作空间架构.md)。本次硬件迁移边界和后续阶段见[完整改造计划](docs/architecture/2026-12-14-实机多站巡检迁移评估与改造计划.md)。
