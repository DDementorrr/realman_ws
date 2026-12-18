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

## 手动复现移动巡检

先在同一个新 Bash 终端执行下面的准备命令，再选一种任务。启动器会自行拉起 Gazebo 和 MoveIt，同一仿真域内一次跑一个任务。离线地图需已放在本机，每个地图目录应有 `manifest.json` 和 `rm4d.npz`。巡检节点使用工作区的 `.venv-reachability/bin/python`。

```bash
cd ~/realman_ws
source scripts/source_sim_env.sh
export ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1
mkdir -p records
out=$(mktemp -d records/manual-mobile-XXXXXX)
sim=scripts/inspection_sim
old=data/reachability/mobile-rm65-20261118
new=data/reachability/mobile-rm65-1p5m-20261120
base=config/experiments/simulation/mobile_ik_baseline.json
echo "$out"
```

仿真巡检默认保留原始深度关键帧。成功任务完成后精简其余原始深度，失败任务保留已存的深度。RGB 照片、位姿和反馈照常记录。需要逐帧复算时，给启动器命令加 `INSPECTION_DEPTH_RECORDING=all` 前缀，或直接给 Python 巡检命令加 `--depth-recording all`。保留数量和字节数见 `run/depth_recording.json`。 [记录规则与验证](docs/build-reports/2026-12-09-巡检实验原始深度记录精简.md)

### 单站，看画面或跑四个用例

`case1` 到 `case4` 各有 5、4、5、4 个目标，`case4` 带低障碍物。想看底盘到站和机械臂拍照，选第一组命令。想复核四例成功率，选第二组。每次重跑都换一个新的输出目录。

```bash
mkdir -p "$out/gui"
bash "$sim/run_mobile_visual.sh" case1 "$out/gui/case1" "$old" "$base"
python3 "$sim/score_mobile_cases.py" "$out/gui" case1
```

```bash
bash "$sim/run_mobile_demo.sh" all "$out/four-cases" "$old" "$base"
```

第一组同时打开 Gazebo 和 RViz。第二组无界面并自动评分，`all` 也可换成单个用例名。两种评分都在用例的父目录写入 `mobile_acceptance.json`。

### 多站，先生成场景，再选扫描或完整拍摄

```bash
python3 "$sim/prepare_multidomain_scenes.py" --output "$out/scenes"
case_dir="$out/scenes/domains3-seed3104"
count=13
```

| 要复现的场景 | `case_dir` 在 `$out/scenes/` 下的目录名 | `count` 全部目标数 |
|---|---|---:|
| 两域第一组 | `domains2-seed3101` | 9 |
| 两域第二组 | `domains2-seed3102` | 9 |
| 三域第一组 | `domains3-seed3103` | 15 |
| 三域视觉恢复实验 | `domains3-seed3104` | 13 |

仅验证原点能否认全各域标识时，运行以下两行。结果看 `scan_domain_coverage.json` 中各域的 `missing_ids`。早期 `run_mobile_scan_only.sh` 把目标数固定为 4，复现按总数触发的补扫应使用下面的入口。

```bash
bash "$sim/run_mobile_multistation.sh" "$case_dir/scene" "$count" "$out/scan" "$old" "$base" --scan-only
python3 "$sim/score_origin_domain_coverage.py" "$case_dir" "$out/scan"
```

要验证连续转站、复测和最终照片，去掉 `--scan-only`。这个启动器默认无界面。任务退出后单独评分，失败的运行也保留评分。

```bash
bash "$sim/run_mobile_multistation.sh" "$case_dir/scene" "$count" "$out/full" "$old" "$base"
python3 "$sim/score_mobile_multistation.py" "$case_dir/scene" "$out/full" > "$out/full/score.json"
cat "$out/full/score.json"
```

底盘停车点由运行时观测和规划选出。对照 `run/multistation_plan.json`、`run/multistation_execution.json` 和 `score.json`，可以分别查到计划、实际执行和照片验收结果。

多站搜索由 `MobileStationPlanner` 管理。共用核心的 `view_search` 负责分阶段预算、初值筛选和解评分，`execution` 管理站点顺序、站内复测与拍摄顺序和撤退时机。仿真适配层提供地图、碰撞、IK、连续路径、观测与动作，并保存照片和实验记录。仿真参数和三阶段筛选门槛见[巡检仿真配置](config/profiles/simulation/inspection.json)。

**想看三站之间怎样转移**，可以手动分两端启动。保留上面准备好场景和变量的终端作为任务端。先在该终端打印场景的绝对路径：

```bash
realpath "$case_dir/scene/scene.sdf"
```

在第二个终端执行以下命令，按提示粘贴刚才的路径。看到 Gazebo 和 RViz 后回到任务端。

```bash
cd ~/realman_ws
source scripts/source_sim_env.sh
export ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1 GZ_PARTITION=manual_mobile_gui
read -r -p '场景 SDF 的绝对路径：' scene_sdf
ros2 launch manipulation_bringup inspection_sim.launch.py world_file:="$scene_sdf" \
  mobile_base:=true headless:=false use_rviz:=true
```

任务端直接启动同一个多站巡检节点并保存退出码。此处已经有仿真进程，无需再启动一份。评分后回到第二个终端按 Ctrl-C 关闭画面和仿真。

```bash
export GZ_PARTITION=manual_mobile_gui
gui_run=$(mktemp -d "$out/full-gui-XXXXXX")
result=0
.venv-reachability/bin/python "$sim/run_mobile_inspection.py" --multi-station \
  --collision-map "$case_dir/scene/collision_map.json" --count "$count" \
  --map-data "$old" --optimization-config "$base" --output "$gui_run/run" \
  > "$gui_run/task.log" 2>&1 || result=$?
echo "$result" > "$gui_run/exit_code"
python3 "$sim/score_mobile_multistation.py" "$case_dir/scene" "$gui_run" > "$gui_run/score.json"
cat "$gui_run/score.json"
```

### 换参数复现不同策略

启动命令的最后两个配置位置依次是地图目录和策略 JSON（扫描模式的 `--scan-only` 放在二者之后）。对比时固定场景与目标数，只替换表中所列输入，并给每次运行取不同目录名。

| 想观察的变化 | 地图或配置 |
|---|---|
| 单站原流程、连续扫描、复用合格复测帧、两项合用 | 依次选 `config/experiments/simulation/mobile_flow_A_baseline.json`、`config/experiments/simulation/mobile_flow_S_link1_scan.json`、`config/experiments/simulation/mobile_flow_R_remeasure_reuse.json`、`config/experiments/simulation/mobile_flow_SR_combined.json` |
| 只换 RM4D 地图 | 同一个策略 JSON，地图参数分别传 `"$old"`、`"$new"` |
| 多站分批尝试 IK 初值 | 固定地图，把 `"$base"` 换成 `config/experiments/simulation/mobile_ik_staged.json` |
| 多站按预计轨迹时间选择站内访问顺序 | 固定地图，选 `config/experiments/simulation/mobile_station_time_order.json` |
| 多站原点补扫、到站换光心 | 使用下面的四个视觉恢复预设 |

例如，在同一三域场景只换新图，跑完仍用多站评分器验收。

```bash
bash "$sim/run_mobile_multistation.sh" "$case_dir/scene" "$count" "$out/full-new-map" "$new" "$base"
python3 "$sim/score_mobile_multistation.py" "$case_dir/scene" "$out/full-new-map" > "$out/full-new-map/score.json"
```

复现 12 月 4 日的视觉恢复对照时选 `domains3-seed3104`、13 个目标和旧图。保有原始记录的机器可以直接用 `records/mobile-visual-recovery-20261204-jmyS6h/presets/`。在只有源码和地图的机器上，运行下面这段即可从基线生成相同参数。四个名字依次表示原流程、只补扫、只换光心、两者合用。

```bash
python3 - "$base" "$out/presets" <<'PY'
import json
import sys
from pathlib import Path

baseline = json.loads(Path(sys.argv[1]).read_text())
dest = Path(sys.argv[2])
dest.mkdir()
for name in ("base", "scan", "probe", "both"):
    preset = dict(baseline, origin_visual_recovery=name in ("scan", "both"))
    if name in ("probe", "both"):
        preset["arrival_visual_recovery"] = "occlusion"
    (dest / f"{name}.json").write_text(json.dumps(preset, indent=2) + "\n")
PY
mode=both
case_dir="$out/scenes/domains3-seed3104"
bash "$sim/run_mobile_multistation.sh" "$case_dir/scene" 13 "$out/3104-$mode" "$old" "$out/presets/$mode.json"
python3 "$sim/score_mobile_multistation.py" "$case_dir/scene" "$out/3104-$mode" > "$out/3104-$mode/score.json"
```

只想复验原点补扫时，在上面的扫描命令中用 `"$out/presets/scan.json"` 替换 `"$base"`，并换新输出目录。完整任务通过后，还要查 `run/events.jsonl` 和原点扫描记录才能判断恢复有没有触发。逐次结果、关键源码、原图和记录对照见[视觉漏检与恢复实验](docs/experiments/2026-12-04-多站巡检视觉漏检与恢复验证.md)。单站种子、模型和站位参数见[移动基座巡检指南](docs/guide/2026-11-30-RM65B移动基座巡检仿真.md)。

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
