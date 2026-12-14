# RM65B 仿真适配器

本包只包含把部署接口映射到 Gazebo 控制器的仿真桥。它依赖 ROS 仿真时钟，不连接机械臂或底盘硬件，也不能作为实机控制后端使用。

运行时入口为 `deployed_sim_bridge`，由 `manipulation_bringup` 的 Gazebo launch 启动。bridge 对外保持原节点名和话题语义，仿真巡检现有命令行与反馈契约不变。

实机 bringup 和容器构建不依赖本包。新增仿真专属能力应放在本包或 simulation bringup，不应放入 rm65b_deployment_adapter。
