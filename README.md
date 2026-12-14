# RM65 多视点移动巡检工作区

本工作区面向 RM65 多视点选取与移动底盘协同巡检，包含仿真/实机双接口、RealSense RGB-D、MoveIt 规划、移动站位与腕部视点选择。抓放规划与执行已归档到工作区外；保留的 F120 只作为机器人碰撞模型。

## 原生环境构建

目标系统使用 Ubuntu 22.04、ROS 2 Humble、Gazebo Harmonic。先安装系统 ROS/Gazebo 依赖，再执行：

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
base=config/mobile_ik_baseline.json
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
| 单站原流程、连续扫描、复用合格复测帧、两项合用 | 依次选 `config/mobile_flow_A_baseline.json`、`config/mobile_flow_S_link1_scan.json`、`config/mobile_flow_R_remeasure_reuse.json`、`config/mobile_flow_SR_combined.json` |
| 只换 RM4D 地图 | 同一个策略 JSON，地图参数分别传 `"$old"`、`"$new"` |
| 多站分批尝试 IK 初值 | 固定地图，把 `"$base"` 换成 `config/mobile_ik_staged.json` |
| 多站按预计轨迹时间选择站内访问顺序 | 固定地图，选 `config/mobile_station_time_order.json` |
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

## 跨机器 Docker 环境

根目录的 `Dockerfile` 独立于 `reaman-inspection/` 的参考镜像。它构建 ROS 2 Humble、Gazebo Harmonic 和主工作区，按架构选择 RealMan SDK，并从固定版本源码编译 RealSense SDK 和 Harmonic 控制插件。请在已运行 Docker Engine 的 x86-64 或 ARM64 Linux 目标机上本机构建：

```bash
bash scripts/docker_build.sh
```

构建完成后可用 `bash scripts/docker_run.sh` 打开仿真终端。也可直接执行完整五目标仿真，前提是 `data/reachability/mobile-rm65-20261118/` 下已有 `manifest.json` 和 `rm4d.npz`：

```bash
bash scripts/docker_run.sh realman-ws:humble-harmonic \
  bash scripts/inspection_sim/run_mobile_demo.sh case1 "records/docker-case1-$(date +%Y%m%d-%H%M%S)"
```

RM4D 数据以只读方式挂载；新记录写入主机 `records/`。实机配置另行挂载，脚本只创建交互终端。先在目标机配置控制器路由和 USB 透传，再执行：

```bash
bash scripts/docker_run_hardware.sh /path/to/site-feedback.yaml /path/to/camera.yaml
# 以下在容器内执行，只启动离线 MoveIt，用于检查实机配置入口：
ros2 launch manipulation_bringup hardware.launch.py use_rviz:=false
```

容器内挂载的参数路径分别是 `/run/realman/site-feedback.yaml` 和 `/run/realman/camera.yaml`。现场连接验证参照 [实机巡检入口](README_HARDWARE_INSPECTION.md)。当前脚本面向无界面运行；若通过 WSL 或 Docker Desktop 部署，须在目标系统验证 host 网络、DDS、机械臂 UDP 回流及 RealSense USB 通道。顶层 `config/` 下的现场 YAML 与 `records/` 不打入镜像。本次本机缺少 Docker，镜像构建与目标机设备透传仍待验证。

## 实机入口与 MoveIt 关闭修复

原生环境从新终端载入 `source source_hardware_env.sh`；容器内则先载入相同脚本。规划/反馈入口默认不启动驱动和运动：

```bash
ros2 launch manipulation_bringup hardware.launch.py
```

运行 `scripts/source_build_deps.sh` 后，两种 MoveIt launch 会只对 `move_group` 设置 `LD_PRELOAD`，让 `moveit_simple_controller_manager` 在进程退出前保持加载。该设置用于规避 Humble MoveIt 2.5.10 退出时插件卸载与 ROS 回调组销毁次序导致的段错误；RViz、Gazebo 和其他 ROS 进程不继承此预加载项。

## 当前文档

统一工作区、模型、相机和实机/仿真职责见 [文档索引](docs/README.md)。所有 `docs/guide/` 文件名使用 `2026-11-30-` 日期前缀；更新指南内容时同步更新文件名和链接。工作区主线与接口划分见 [架构指南](docs/guide/2026-11-30-工作空间架构.md)。
