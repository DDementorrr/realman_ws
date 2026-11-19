# 移动基座单站位巡检仿真

仅限隔离仿真，不接入实机底盘。原点扫描依靠在线 RGB-D 观测，域中标记真值仅用于事后评分；障碍使用事先给定的静态碰撞地图，不实现探索或未知障碍导航。移动底盘为 0.75×0.45 m 的平面 x/y/yaw 模型。巡检视点的高度在 0.30–0.50 m 范围内采样选择，初始扫描高度为 0.15 m。同组视点保持同一 XY/yaw，可分别选择高度。DART 和关节反馈不代表真实底盘控制、里程计或动力学。

在工作空间根目录运行。脚本会记录本次场景文件，并在正常退出、任务失败或中断时清理本次启动的 Gazebo、MoveIt 和 RViz 进程：

```bash
bash scripts/inspection_sim/run_mobile_demo.sh all records/mobile-my-run
```

需要同时查看 Gazebo GUI、RViz 和任务输出时运行单个用例：

```bash
bash scripts/inspection_sim/run_mobile_visual.sh case1 records/mobile-visual
```

输出目录必须不存在；也可将 `all` 换成 `case1` 至 `case4`。清理逻辑只匹配当前输出目录中的场景文件，不会按全局进程名关闭其他 ROS 仿真。使用 ROS domain 86 和 `scripts/source_sim_env.sh` 环境。脚本默认读取 `data/reachability/mobile-rm65-20261118`，可用第三个参数指定地图目录。地图需与当前模型及配置散列匹配，可用以下命令重建：

WSL 下 GUI 入口默认使用 llvmpipe 软件渲染，可通过环境变量覆盖 `LIBGL_ALWAYS_SOFTWARE` 和 `GALLIUM_DRIVER`。

```bash
source scripts/source_sim_env.sh
.venv-reachability/bin/python scripts/reachability/run.py --config config/reachability_rm65_controller_1p5m.json --out data/reachability/mobile-rm65-20261118 sample
.venv-reachability/bin/python scripts/reachability/run.py --config config/reachability_rm65_controller_1p5m.json --out data/reachability/mobile-rm65-20261118 index
```

四个用例的 `(点种子, 域种子, 点数)` 分别为 `(20261112, 3, 5)`、`(20261113, 12, 4)`、`(20261114, 20, 5)`、`(20261115, 32, 4)`；最后一例含低障碍。码分布于 0.6×0.6 m 域，域中心在 4×4 m 内随机，正面朝原点。扫描未识别全部目标时任务失败，不用真值补全。

初始 Home 后，Link1 yaw 扫描过程中采集同步 RGB-D、关节反馈和 PnP。共同最佳角度按同帧识别数量、码群到画面中心距离和重投影误差排序记录。由相机目标和手眼 TF 转到末端目标，沿用实机三阶段视点降级规则。确定相机光心和光轴后，围绕相机自身光轴生成 0°、90°、180°、270° 四种 Roll 候选，再通过固定相机-TCP 外参换算为四个 TCP 目标并分别做完整逆解，不限制 Link6 角度。站位朝向采用码群的前向或横向对准，到站后 Link1 Home 指向码群。RM4D 用于候选生成和排序，随后检查底盘占地、导航和升降路径、视线、IK 和 MoveIt 路径。到站后保存 Home 画面并以新 RGB-D 复测、重选高度和视点。排序为有限候选启发式，碰撞检查使用离散采样和运输包围球。

每个 `caseN/run` 中 `homestart_*` 保存初始 Home 画面，`origin_pnp_best_group_*` 保存共同最佳 PnP 画面，`selected_station.json` 保存候选站、规划底盘路径、每个视点的高度和构型；`rejections.jsonl` 记录拒绝原因；`base_arrival_home_*` 保存底盘到站后 Home 观测；`id*_remeasure_*` 保存相机到点复测，`id*_confirmed_view.json` 保存降级等级、视点、高度和构型，`id*_photo*` 保存最终拍摄；`base_feedback.json`、`arm_feedback.json` 和 `summary.json` 保存反馈、路径和状态。`mobile_acceptance.json` 汇总成功率，缺失或失败计入分母。底盘开销包括反馈 XY 路径长度（米）、yaw 累计绝对变化（弧度）和高度变化（米）；机械臂开销是任务期间各关节反馈绝对位移之和（弧度），包括扫描和回位。

移动仿真 RGB-D 为 1280×800；其内参是旧仿真内参水平放大两倍并垂直中心裁切的近似，不是 D455 实测标定。`config/d455_site_rgbd.yaml` 请求实机 RGB 1280×800×15、原生深度 640×480×15 并对齐到彩色；设备实际支持及输出尺寸必须现场验证，驱动的 `CameraInfo` 为实机内参来源。旧巡检启动入口可指定 `color_profile:=1280x800x15`，默认值保持不变；没有连接设备的情况下不能声称该模式已经成功运行。实机机械臂运动仍需单独授权。

固定基座实机巡检提供两个入口，使用同一套相机、MoveIt 和运动流程。四档相机光轴 Roll 使用 `ros2 run inspection_pkg hardware_auto_inspection_v2 --output records/inspection-discrete`，连续 Roll 使用 `ros2 run inspection_pkg hardware_auto_inspection_v2_continuous --output records/inspection-continuous`。在命令后追加 `--preview` 可只规划预览。两者都保留现场交互式运动授权。
