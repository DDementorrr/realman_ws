# 实机接口与隔离仿真桥

`deployed_sim_bridge` 只用于仿真，以 Gazebo 控制器反馈发布兼容 RealMan 的状态话题，并将部署 MoveJ 请求送入仿真控制器。它需要 `use_sim_time=true`，不加载设备或网络 SDK。

RViz 面板的部署 profile 读取 RealMan 原生关节反馈和巡检目标，仿真 profile 使用 Gazebo joint_states。固定 CTAG F120 几何属于共享机器人模型；本包不提供夹爪驱动/开合操作节点。历史 Modbus 夹爪适配源码已归档至 `/home/ww/realman_ws-archive/src/ros2_adapters/rm65b_deployment_adapter/`。
