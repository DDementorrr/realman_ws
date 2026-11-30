# RM65 多视点巡检工作空间

当前工作区聚焦 RM65 多视点选取、视觉巡检、离线可达性分析和实机/仿真接口。抓放场景、MTC 执行、旧阶段测试及上游参考材料已移到 `/home/ww/realman_ws-archive`，不属于当前构建入口。仍在巡检中使用的标准 CTAG F120 固定碰撞模型保留在校准机器人模型内。

## 构建与仿真

```bash
cd ~/realman_ws
bash scripts/build_workspace.sh
python3 scripts/verify_migration_manifest.py
python3 scripts/verify_unified_workspace.py
bash scripts/verify_environment.sh

# 独立仿真终端（域 86）
source scripts/source_sim_env.sh
ros2 launch manipulation_bringup visual_box.launch.py
# 随机视觉多视点巡检仿真
bash scripts/inspection_sim/run_demo.sh records/inspection-demo 20261130 5
```

视觉盒仅启动 RM65、F120 固定几何、D455 RGB-D、MoveIt 和仿真控制器。它保留原生 MoveIt Plan/Execute，用于基础场景接口检查。

## 实机接口

新终端加载 `source source_hardware_env.sh`，然后使用统一 bringup 的硬件入口：

```bash
ros2 launch manipulation_bringup hardware.launch.py
```

硬件入口默认不启动驱动或运动执行。驱动、相机和巡检流程可按各自现场配置单独启用。离线检查命令为 `bash tools/verify_offline.sh`。本轮只做仿真和离线验证，没有启动实机驱动或执行实机运动。

## 模型与文档

实机与仿真共享 `src/realman_rm65/rm_description` 中校准过的 RM65、D455 和标准 F120 模型，D6 为 0.1668000072 m；相机与夹爪安装值以该模型配置为准。`docs/guide/统一工作空间与实机仿真隔离.md` 说明目录职责和接口边界，`docs/guide/RM65B随机视觉巡检仿真验收.md`、`docs/guide/RM65B移动基座巡检仿真.md` 和 `docs/guide/RM65B实机自动巡检预览与执行.md` 说明巡检流程。清理及验证结果见 `docs/build-reports/2026-11-30-RM65多视点巡检工作区整理报告.md`。
