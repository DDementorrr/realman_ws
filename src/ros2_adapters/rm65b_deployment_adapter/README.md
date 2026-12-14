# RM65B 部署接口契约

本包保留与 RM65B 部署话题有关的单位、限位和 CTAG 命令编码契约。包内不启动节点、不访问设备，也不依赖 Gazebo。

Gazebo 控制器桥已独立放入 rm65b_simulation_adapter。桥接节点只消费仿真关节反馈，并要求 use_sim_time=true。

CTAG q/开口换算是 CAD 仿真假设，不代表已测量的 F120D 连杆或夹持力标定。本包不提供夹爪驱动/开合操作节点。历史 Modbus 夹爪适配源码已归档至 /home/ww/realman_ws-archive/src/ros2_adapters/rm65b_deployment_adapter/。
