# RM65B 仿真工作流与接口说明

## 启动视觉盒

```bash
cd ~/realman_ws
source scripts/source_sim_env.sh
ros2 launch manipulation_bringup visual_box.launch.py
```

视觉盒启动 Gazebo、MoveIt、RM65 校准模型、固定 F120 几何、D455 和一个红色参考盒。默认仿真域为 86。无界面检查可加 `headless:=true use_rviz:=false`，再在同一仿真域运行 `python3 scripts/verify_visual_box_runtime.py --output records/visual-box/result.json`（会执行小幅仿真关节往返）。

## RViz 和数据接口

- 仿真控制器给出关节反馈，统一的 `/joint_states` 供 MoveIt 和 RViz 使用。仿真 MoveIt 将轨迹交给 `rm_group_controller`；实机反馈和 MoveJ 接口使用独立硬件入口。
- 在 `MotionPlanning` 中设置目标，以原生 **Plan / Execute** 完成规划和执行。`RM65B Operator` 面板保留实时关节反馈、目标位姿编辑与更新、速度设置和相应执行入口。更新目标只改变规划目标，不等于下发运动。
- D455 彩色、深度和标定信息由仿真桥提供。巡检选择视点时使用视觉观测与对应 TF；模型和 Gazebo 场景坐标可用于测试对照。

## 多视点巡检

视觉盒用于检查基础接口。完整流程见[随机视觉巡检仿真](RM65B随机视觉巡检仿真验收.md)和[移动基座巡检仿真](RM65B移动基座巡检仿真.md)。模型和实机/仿真的隔离规则见[统一工作空间说明](统一工作空间与实机仿真隔离.md)。旧抓放说明原文移至工作区外的 `realman_ws-archive/docs/guide/`。
