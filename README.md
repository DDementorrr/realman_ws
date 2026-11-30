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

仿真终端：

```bash
source scripts/source_sim_env.sh
ros2 launch manipulation_bringup visual_box.launch.py
```

完整移动巡检示例会生成场景、启动 Gazebo/MoveIt，识别五个标记、选取站位、执行到站、复测视点并保存照片及关节/底盘反馈：

```bash
source scripts/source_sim_env.sh
bash scripts/inspection_sim/run_mobile_demo.sh case1 "records/mobile-inspection-$(date +%Y%m%d-%H%M%S)"
```

任务输入、场景种子、优化器配置及验收数据说明见 [移动基座巡检指南](docs/guide/2026-11-30-RM65B移动基座巡检仿真.md)。仿真验证结果记录于 [2026-11-30 移动巡检仿真报告](docs/build-reports/2026-11-30-移动巡检仿真任务分析.md)。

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
