# inspection_pkg 巡检任务包

来自外部 `reaman-inspection` 的任务包副本（来源提交 `23af4005736be20574f3e7247e6365758d32ead9`）。当前活动开发位置为 `realman_ws/src/inspection_pkg`；根目录的交付仓库仅作来源参考，不参与构建。跨机器部署优先使用仓库根目录的原生架构 Docker 镜像；详见根 README 与 `scripts/docker_run_hardware.sh`。

机械臂官方包在 `src/realman_rm65`，相机驱动在 `src/realsense-ros`。编译：

```bash
cd ~/realman_ws
bash scripts/build_workspace.sh
```

`arm_node` 保留两套接口：`simulation:=false` 使用 `/rm_driver/movej_cmd`、`/rm_driver/movej_result`；`simulation:=true` 使用 `trajectory_action` 指定的 FollowJointTrajectory action，默认 `/rm_group_controller/follow_joint_trajectory`（CTAG仿真与官方 rm_control 对应）。旧 CTM 场景可显式传 `/rm65b_arm_controller/follow_joint_trajectory`。Movej 六轴 joint 单位为 rad，speed 为百分比；Bool 应答不能替代关节到位与反馈新鲜度检查。

`inspection.launch.py` 默认不启动机械臂任务、相机或视觉对准。共享模型拥有 Link6→camera_link，相机驱动拥有其内部 TF，因此 `tf_from_calibration` 默认关闭。不要再同时发布同名静态 TF。独立旧模型需要该节点时应显式选择。

点位表在 `config/waypoints.yaml`，运行数据默认在 `~/realman_ws/data/inspection/photos`；可通过节点参数覆盖。实机运动、自动使能与巡检状态机须在现场单独验收。工作空间合并仅验证包可构建、接口匹配及基础视觉盒仿真，不代表旧巡检流程已完成实机验收。

统一入口和隔离方式见 [工作空间合并指南](../../docs/guide/2026-11-30-统一工作空间与实机仿真隔离.md)。

现场识别、逐码人工执行与图像/关节/TCP记录见 [实机现场逐码拍摄流程](../../docs/guide/2026-11-30-RM65B实机逐码拍摄与MoveIt手动执行.md)。入口 `site_inspection_walkthrough` 只向 RViz OperatorPanel 发布 `/manipulation/rm65b/set_goal_pose` 或 `set_goal_joints` 预览目标，不发布任何机械臂运动消息。

在线RGB-D随机目标的**自动仿真巡检**入口是 `scripts/inspection_sim/run_demo.sh`，支持原生MoveIt、地图+MoveIt、旧流程MoveJ适配及地图+MoveJ四条链路，详见[随机视觉巡检验收指南](../../docs/guide/2026-11-30-RM65B随机视觉巡检仿真验收.md)。共享`viewpoints.py`与`align_node`的理想视点统一为码面法线方向0.30m；Home/扫描/逐码状态切换、候选发布、到位和照片分别留证。该自动入口拒绝实机域和硬件节点，未替代现场授权与标定验收。
