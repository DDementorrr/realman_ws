> 本文件其余内容是旧流程记录，不作为当前启动说明。当前操作以 [自动巡检与可选测试预览](docs/guide/2026-11-30-RM65B实机自动巡检预览与执行.md) 为准：默认不做前置预览，仅 `--preview` 手动测试时生成概览。下文保留旧版本开发记录，参数和流程不再作为当前操作入口。

# RM65B实机自动巡检快速指南

**开发完成：2026-11-13**

## 快速启动（两个终端）

### 终端1：硬件栈
```bash
cd /home/ww/realman_ws
bash scripts/start_hardware_stack_udp.sh
```

等待启动完成，确认RViz中：
- 机械臂模型跟随实际运动
- ArUco标记有框选和ID显示

### 终端2：自动巡检
```bash
cd /home/ww/realman_ws
bash scripts/run_hardware_inspection.sh
```

按提示操作：
1. 确认安全检查清单
2. 输入'y'开始巡检
3. 每个目标会显示目标关节，再次输入'y'确认执行
4. 观察机械臂运动（5%安全速度）
5. 完成后查看输出目录

## 安全参数

- **速度**：5%（安全）→ 15%（待验证）
- **碰撞余量**：关节限位预留5°
- **用户确认**：每个目标执行前等待输入
- **紧急停止**：硬件急停 / Ctrl+C / 输入N

## 输出结果

数据保存在 `records/hardware-inspection-YYYYMMDD-HHMMSS/`：
- `id_X_capture_TIMESTAMP_joints.json` - 关节状态
- `id_X_capture_TIMESTAMP_aruco.json` - ArUco观测
- `inspection_summary.json` - 总结报告

## 故障排查

| 问题 | 检查 |
|------|------|
| plan_best_pose服务不可用 | `ros2 service list \| grep plan_best_pose` |
| 机械臂不响应 | 检查UDP反馈：`ros2 topic hz /joint_states` |
| 目标被拒绝 | 检查关节是否超出安全范围 |
| ArUco不可见 | 调整机械臂姿态或标记位置 |

## 详细文档

- 开发完成报告：`docs/build-reports/2026-11-13-实机自动巡检开发完成.md`
- 硬件验收：`docs/build-reports/2026-11-13-实机硬件连接验收.md`
- 使用指南：`docs/guide/2026-11-30-RM65B实机逐码拍摄与MoveIt手动执行.md`

## 当前限制

- 当前实机脚本默认使用本轮 Home 视觉快照；目标丢失会记录并继续，运动故障会尽力回 Home。
- 未建立的现场点云、支架和线缆不会自动成为碰撞物。
- 规划器默认值来自 `config/inspection_planning.json`；改变模型、障碍或任务分布后应重新比较。

离线规划器比较见 `records/planner-comparison-20261114/`。

## Docker 迁移

本工作区使用根目录的镜像和 [Docker 构建与运行入口](README.md#跨机器-docker-环境)。将目标机自己的反馈和相机 YAML 作为参数传给 `scripts/docker_run_hardware.sh`；容器内路径分别为 `/run/realman/site-feedback.yaml`、`/run/realman/camera.yaml`。容器没有预配 RViz 显示，使用 `use_rviz:=false` 做无界面检查。脚本只载入实机环境，不自动连接设备或执行运动。
