# RM65B 抓放起点与仿真、实机共享插件

更新日期：2026-10-28。本文说明当前实现与本轮拆分结果；不代表实机执行已经验收。

## 1. 起点是否必须固定

**规划可以从不同关节姿态开始，但已经生成的任务只能从它记录的起点执行。**

`pick_place_mtc/src/plan_pick_place.cpp` 将获取到的 PlanningScene 当前机器人状态放入 MTC 的 `FixedState("current state")`。这里的 FixedState 是“本次规划固定一份起点快照”，并不是要求机器人总在同一个 home/ready 姿态。任务末尾的 `return Home` 才使用配置中的命名姿态（当前示例为 `ready`）。

当前行为有四个容易混淆的地方：

1. **规划与执行分开。** 仿真中的 `plan_pick_place` 启动后生成候选并保持服务；面板“重新规划抓放”调用 `/pick_place/replan`，以新起点生成候选。“执行抓放”调用 `/pick_place/execute`，只执行已选候选。原生 RViz 的 Plan 按钮只做普通 A→B 规划，也不会更新 MTC 任务。
2. **规划后移动会使旧起点失效。** 发布候选前及执行前都会核对实际关节；起点容差至多为 `0.01 rad`（约 0.57°），执行前反馈时效要求不超过 1 s。因此先拖动执行到另一个观察位，再点击旧抓放任务，通常应被拒绝，需要从新状态重新生成候选。
3. **看得到不等于全任务可行。** 还须满足抓取姿态 IK、预抓取连接、直线接近、抬升、搬运、放置、撤退和回 Home 的完整路径及碰撞约束。当前抓取 IK 每个生成姿态最多保留 2 解、单次超时 0.25 s；放置 IK 最多 8 解、单次超时 1 s。搜索有预算，失败也不等于数学上绝对不可达。
4. **视觉入口有观察动作。** `vision_pick_place.launch.py` 的 `auto_execute:=false` 只关闭自动抓放；腕部观察动作仍会自动进行。只修改面板物体显示来源也不会改变规划器订阅的 `/object_pose`。

换起点的正确次序是：机械臂停稳且相机可识别目标 → 点击“重新规划抓放” → 等待“抓放规划：就绪” → 点击“执行抓放”。重新规划本身不运动；失败清除旧候选，可再次尝试。任务执行、重置、重新规划互斥，故障锁存不会被重新规划清除。

终端等价入口为 `ros2 service call /pick_place/replan std_srvs/srv/Trigger '{}'`。请求会等待完整规划结果。`/pick_place/plan` 是共享规划器的下层接口；使用仿真任务时应调用带执行互斥的 `/pick_place/replan`。

当前服务只保证从新反馈重新尝试完整 MTC，不保证任何可见目标或任意起点都能求解。

## 2. 本轮找到的实际失败

本机 `plan_pick_place_206894_*.log` 中，同一任务有 5 条 `accepted=1`，随后报错：

```text
scene changed during candidate generation; archive retained, nothing published
```

对应归档 `/tmp/pick-place-candidates-29402a97bb4ce40135e52829.yaml` 记录了有效候选，但没有最终选中解的完整发布绑定。因此这次是**候选生成期间场景变化，完整结果未发布**，不能归因于初始位姿不可达。日志、归档是本机临时诊断材料，不属于迁移资产。

以前执行端只显示 `candidate_binding_missing_or_unsupported`，隐藏了上游失败。本轮增加 `/pick_place/planning_status`，传递 `waiting/planning/ready/failed` 和具体原因；已连接的执行端可在任务拒绝响应中显示 `planner_failed: ...`。这条诊断不会授权执行，也不替代候选绑定检查。仿真入口设置 `keep_alive=true`，失败后保持服务、允许重试；独立可执行程序默认保留原单次失败退出行为。

原视觉入口的连续观测会不断改写场景，使长规划失效。本轮改为显式的静态任务采样：`vision_pick_place.launch.py` 启用 `snapshot_mode=true`，连续图像输出 `/perception/object_pose_live`；每次规划调用 `/perception/capture_target`，检查最新识别和图像时效（默认 1 s），仅将这一帧发布到 `/object_pose` 与碰撞观察。规划器等待对应图像时间戳和新的 SceneSync revision 确认，再取当前关节状态规划。

这使重复相机帧不再改写任务目标。面板物体来源可选 `/perception/object_pose_live` 观察实时位置；`/object_pose` 是本轮已采集目标。移动相机观察位后再次点击重新规划，就会使用新图像及图像时刻 TF。无识别、旧图像或场景未确认时会拒绝，不会退回上一目标。

该模式针对抓放期间物体静止的任务，不是动态物体跟踪：采样后目标观测不再自动写入任务场景，物体被外部移动后须重新采样/规划。其他场景/障碍更新、起点校验、候选绑定和故障门禁继续生效。普通外部感知入口仍默认连续发布，需显式配置 `snapshot_mode` 和 `target_capture_service` 才采用此模式。

可在启动抓放场景前打开以下只读监视终端，各终端使用同一 ROS domain：

```bash
source scripts/source_pick_place_env.sh
ros2 topic echo /pick_place/planning_status --qos-durability transient_local
# 连续视觉定位（不同于任务快照）：
ros2 topic echo /perception/object_pose_live
# 其余命令分别放在其他终端：
ros2 topic echo /perception/scene_revision --qos-durability transient_local
ros2 topic echo /perception/scene_ready --qos-durability transient_local
ros2 topic echo /pick_place/planning_metrics --qos-durability transient_local
ros2 topic echo /joint_states --once --qos-reliability best_effort
ros2 topic echo /object_pose --once --qos-durability transient_local
```

## 3. 算法究竟属于哪里

“资产 + 成熟规划库 + 项目适配”这个划分基本正确，但核心规划算法并非主要藏在瑞尔曼官方控制接口中：

| 层次 | 当前职责 | 实机迁移关系 |
| --- | --- | --- |
| RM65B/夹爪资产 | URDF、碰撞网格、关节、TCP、安装关系 | 复用模型，核对实物尺寸、零位与 TCP |
| MoveIt / OMPL / KDL / FCL / MTC | 运动学、采样规划、碰撞、时间参数化、任务求解框架 | 两端共用成熟库；本轮没有修改其源码 |
| 项目 MoveIt 配置 | SRDF、规划组、IK、限速、规划器和控制器映射 | 模型与规划配置可复用；执行映射须匹配真实驱动 |
| 项目任务与交互包 | 感知几何、场景生命周期、抓放步骤、候选评分/绑定、执行协议、面板 | 属于项目新增功能，许多可跨仿真/实机使用 |
| 仿真后端 | Gazebo world、桥接、模拟控制、真值/接触/附着反馈、reset | 实机替换这一层，而非重写整个任务规划 |
| 厂家实机驱动 | 控制器通信、真实状态和硬件执行 | 是执行与反馈接口；不是 OMPL 或 KDL 的替代实现 |

`ros2_adapters` 表示项目自建适配区，不能据此将其中所有包都视为 Gazebo 专用脚本。特别是 `pick_place_mtc` 自己实现了任务图、抓取/放置约束、多候选评估和绑定；这些不是厂家资产自带的能力。

## 4. 现在可以独立构建的共享包

以下 7 包均位于 `src/ros2_adapters/`，包清单不依赖 Gazebo、仿真启动包或机器人资产包。机器人模型、任务参数、相机话题等从外部传入。“不依赖仿真”不等于“不需要模型/传感器/MoveIt 服务”。

| 包 | 共享功能与主要接口 | 使用边界 |
| --- | --- | --- |
| `pick_place_perception` | RGB-D/ArUco、障碍几何；输出 `/object_pose`、标准 `CollisionObject` | 真实相机需内参、TF、编码/深度尺度、物体/标记配置；连续目标链限制见上文 |
| `pick_place_scene` | 对接 `/apply_planning_scene`、`/get_planning_scene`，确认场景并发布 ready/revision | 不读取 Gazebo 私有真值；附着写入仍需与执行端协调 |
| `pick_place_mtc` | 输入位姿、当前状态与 PlanningScene，输出完整任务、指标、候选绑定和规划状态 | 不直接操作仿真附着；搜索预算和任务配置影响可行性 |
| `pick_place_runtime` | 纯 Python 执行协议、输入/版本门禁、候选绑定、故障锁存 | 不依赖 ROS/Gazebo；具体执行和状态来源由后端提供 |
| `pick_place_moveit`（本轮新增） | `RosActionBackend` 将注入的 ROS action 客户端接入公共执行协议 | 是库，不是新的硬件任务执行服务；需提供 goal 构造器 |
| `manipulation_moveit_adapter` | 位姿请求映射至 MoveGroup | 旧 `target_pose` 入口会规划并执行，须与面板预览入口区分 |
| `rm65b_operator_panel` | 独立 RViz 插件，展示反馈/目标/IK、编辑限速、同步原生目标和任务触发 | 不改 RViz 源码；实机物体显示选择真实 `/object_pose`，不选 `[sim]` 真值 |

本轮从 `pick_place_sim` 移走了两项通用实现：

- `RosActionBackend` → `pick_place_moveit.ros_action_backend`。
- `ExecutionFaultLatch` → `pick_place_runtime.execution_fault_latch`。

旧脚本位置保留薄兼容导入，原仿真节点使用共享实现。其他包不做物理搬家；以 ROS 包边界和独立构建集划分，保持现有 launch、包名和接口稳定。

在已安装 Humble、MoveIt 与 MTC 依赖的机器上：

```bash
cd ~/realman_ws
bash scripts/build_shared_plugins.sh
```

脚本在干净环境只构建上述 7 包，产物为 `install/shared_plugins`；不加载完整工作空间、Gazebo 或控制插件 overlay，也不构建机器人资产/驱动。它优先使用本机已有 `.third_party/mtc/debroot/opt/ros/humble`，没有该目录时使用系统 MTC。

启动共享节点用新的终端，仅加载这套环境：

```bash
cd ~/realman_ws
source /opt/ros/humble/setup.bash
# 本机使用解包 MTC 时额外设置；系统已安装 MTC 时可省略：
shared_mtc="$PWD/.third_party/mtc/debroot/opt/ros/humble"
if [ -d "$shared_mtc/share/moveit_task_constructor_core" ]; then
  export AMENT_PREFIX_PATH="$shared_mtc:${AMENT_PREFIX_PATH:-}"
  export CMAKE_PREFIX_PATH="$shared_mtc:${CMAKE_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$shared_mtc/lib:${LD_LIBRARY_PATH:-}"
  export PYTHONPATH="$shared_mtc/local/lib/python3.10/dist-packages:$shared_mtc/lib/python3.10/site-packages:${PYTHONPATH:-}"
fi
source install/shared_plugins/local_setup.bash
ros2 pkg prefix pick_place_moveit
```

对接外部 MoveIt、TF、关节反馈和相机时，已有公共 launch 可分别使用：

```bash
# 各命令分别运行；替换为经过核对的外部 ROS 参数 YAML 绝对路径：
ros2 launch pick_place_perception perception_external.launch.py \
  perception_config:=/ABS/perception.yaml use_sim_time:=false
ros2 launch pick_place_scene scene_sync_external.launch.py \
  scene_config:=/ABS/scene.yaml use_sim_time:=false
ros2 launch pick_place_mtc plan_pick_place_external.launch.py \
  planning_config:=/ABS/planning.yaml task_config:=/ABS/task.yaml \
  candidate_config:=/ABS/candidates.yaml use_sim_time:=false keep_alive:=true
```

`planning.yaml` 必须包含实际机器人描述、SRDF、IK 和规划参数；`task.yaml` 提供真实 TCP、组名、抓放几何等。上述命令不会启动真实控制器，也不是接实机即可运动的成品配置。仿真对接时改用 `use_sim_time:=true`，并保证同一 ROS domain 与时钟来源。已有规划器仍在运行时不要再启动同名任务规划器。

## 5. 必须留在后端的内容与下一步

| 当前包/功能 | 处理方式 |
| --- | --- |
| `pick_place_sim` 的 attachment/contact/真值/reset/模拟执行器 | 保留在仿真后端；`attachment_transport.cpp` 是 Gazebo 附着桥，不属于共享规划插件 |
| `robot_gazebo`、`manipulation_bringup` 当前 Gazebo launch | 留在仿真侧；实机使用独立启动和真实控制器映射 |
| `pick_place_demo`、`manipulation_demo` | 混合示例/配置/观察动作，不整体宣称可移植 |
| 真实夹爪驱动与相机驱动 | 独立硬件边界；夹爪 SDK dry-run 不是实机成功证据 |

尚不能把 `execute_pick_place.py` 整体移到“共享包”就称为完成解耦：它仍依赖 Gazebo 物体位置、附着/接触应答、世界坐标偏移和 reset。实机任务执行器需要真实轨迹终态、夹爪成功条件、物体/TCP 观测及附着状态确认与恢复流程，再接到现有公共执行协议。公共层共用 MoveIt action 和场景接口；后端负责证明动作是否真的完成。

显式采样和重复规划的实现与验证见[可视化重新规划报告](../build-reports/2026-10-28-RM65B可视化重新规划与视觉目标快照.md)。随后可接入真实反馈与影子规划，再补真实夹爪和任务执行后端。无需重写成熟规划算法，也不应为此再引入一套总框架。

本轮构建和检查结果见[构建报告](../build-reports/2026-10-28-RM65B抓放失败定位与共享插件拆分.md)。现场验证顺序见[实机测试与标定清单](RM65B实机测试与标定清单.md)。
