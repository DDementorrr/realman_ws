# RM65B 实机巡检与标定清单

按顺序检查。软件离线通过后，再到现场核对设备反馈；现场反馈和局部试动均通过后，再运行多视点巡检。

1. 从新终端 `source source_hardware_env.sh`，以默认参数启动 `ros2 launch manipulation_bringup hardware.launch.py use_rviz:=false`。默认仅启动模型和规划服务，不连接设备。用 `bash tools/verify_offline.sh` 核对驱动可加载、模型和相机消息依赖。
2. 对照[统一基准模型](RM65统一基准模型.md)，核对控制器六轴关节顺序、零位、限位和 D6；检查现场相机、支架、F120 和线缆与 MoveIt 碰撞几何一致。F120 作为固定几何保留。
3. 核对 RealSense 型号、序列号、图像分辨率、内参与深度单位；分别检查控制器 TCP、Link6 到相机的安装外参、相机光学坐标系。确认 RGB、深度和 TF 在拍摄时刻可匹配。
4. 根据[实机自动巡检指南](RM65B实机自动巡检预览与执行.md)启动现场 UDP 反馈入口。检查 `/joint_states` 连续更新、方向和控制器一致，确认当前 Home 能看到所需 ArUco。先用 `--preview` 检查每个候选视点和关节路径。
5. 现场具备试动条件后，先验证低速、小幅 MoveJ 的开始、到位反馈和停止手段，再运行巡检。记录每个 ID 的实际视点、RGB-D、反馈关节、TF、照片质量和是否返回 Home。

每次保留模型版本、现场配置、标定日期和对应的 `records/` 路径。软件离线规划无法确认相机外参偏差、现场障碍和控制器实际插补；这些按现场记录验收。旧抓放版清单原文移至 `realman_ws-archive/docs/guide/`。
