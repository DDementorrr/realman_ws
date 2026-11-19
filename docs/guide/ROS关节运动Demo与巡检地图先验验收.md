# ROS 逐关节运动 Demo 与后续巡检验收

2026-11-11。硬件工作空间独立于主工程。本轮只完成只读预览，没有执行运动；实际运动由现场人员手动启动并逐轴确认。不要启动历史自动巡检或自动 Home 脚本来代替此 demo。

## 一、显示与只读预览

终端一：

```bash
bash /home/ww/realman_ws/tools/joint_demo.sh view
```

入口统一 ROS_DOMAIN_ID=43、ROS_LOCALHOST_ONLY=1，自动 source 硬件环境。复用已运行的 driver、robot_state_publisher 和深度着色节点；若不存在则启动。启动 driver 会建立 TCP 并配置反馈，并非完全被动监听，但不会发送运动、使能、修改 DH 或坐标系的命令。复用已有 RSP 时检查其模型末段长度，不一致则退出。

`view` 会打开两个 RViz 窗口：机械臂窗口显示实时网格、目标法兰坐标轴及关节段 FK 轨迹；相机窗口显示 RGB、原始深度与对齐深度的彩色图。当前 WSLg 中把这些显示合在一个 RViz 布局会触发段错误，拆分显示已通过只读启动测试。轨迹线是关节插值的几何预览，不是控制器实际返回轨迹，也不是 MoveIt 避障规划。此入口不含旧自定义操作面板。WSLg 的 RViz Pose display 插件会导致当前布局段错误，因此目标位姿用 MarkerArray 绘制三色法兰坐标轴；另发出的 `/joint_demo/goal_pose` 话题可由独立安全的 Pose 展示器订阅。

`view` 在当前 ROS 域找不到 `/camera` 节点时启动 D455，已运行则复用，不重复占用 USB。启动前须在 Windows 通过 usbipd 将设备 attach 到 WSL。图像空白时检查 `/camera/color/image_raw`、`/camera/depth/image_rect_raw`、`/camera/aligned_depth_to_color/image_raw` 的 publisher 数和帧率，并确认相机、driver、RViz 均在域 43。深度彩色话题使用 0.25–3 m TURBO，0、65535、范围外深度为黑色；用于显示，不替代原始深度测量。二维 Image 不依赖相机相对机械臂的 TF 正确性。

终端二：

```bash
bash /home/ww/realman_ws/tools/joint_demo.sh preview --axes 1 \
  --delta-deg 5 --speed-percent 5
```

默认等待 20 秒稳定状态，显示该轴目标 30 秒后退出；可以用 `--preview-hold-seconds 120` 延长。preview 不创建运动/停止发布器。默认按离限位较远方向偏转 5°；用 `--direction positive` 或 `negative` 显式选择。不是固定正方向，也不是从旧日志姿态开始。生成模型的 joint6 origin 为 `0 -0.1668000072 0`（以当次控制器读取值为准），不修改主工程标准 URDF 和现有地图。

## 二、现场手动执行与判据

先确认示教操作已停止、现场值守与实体急停可用、所选方向无夹爪/相机/环境干涉。建议先单轴，再逐轴：

```bash
# 先单轴：输入 GO 才执行，随后自动返回本次基线
bash /home/ww/realman_ws/tools/joint_demo.sh run --axes 1 \
  --delta-deg 5 --speed-percent 5

# 单轴确认后，可新开一轮；每一个轴都要单独输入 GO
bash /home/ww/realman_ws/tools/joint_demo.sh run --axes 1 2 3 4 5 6 \
  --delta-deg 5 --speed-percent 5
```

流程：读取当次控制器 DH → 20 秒静止检查 → ROS/TCP 反馈、使能/报警与基座/工具坐标检查 → FK 回代 → 裸臂自碰撞离散检查 → RViz 目标预览 → 该轴 GO → 偏转 5° → 到位稳定 → 自动返回起始角 → 下一轴 GO。5 是厂商 MoveJ 速度比例 5%，不是 5°/s。相邻两轴不同时运动；每一轴去程和回程是两条命令。

执行前要求工具/工作坐标为单位变换，FK 残差 ≤2 mm / 0.5°；限位保留 0.25° 余量。裸臂检查以 0.01° 离散检测各关节段，但不包含未建模的夹爪、相机支架、线缆和现场障碍物，不能视为完整安全认证。模型长度校准也不等于新支架的碰撞网格已校准。

运动接口为官方 `/rm_driver/movej_cmd`，`rm_ros_interfaces/msg/Movej`，6 轴弧度、speed=5、block=false、trajectory_connect=0。读取 `/joint_states`、`/rm_driver/udp_joint_en_flag`、`/rm_driver/udp_joint_error_code`，结合独立 TCP 当前状态与 `/rm_driver/movej_result` 判断。要求六轴最大目标误差 <0.08° 并保持 >0.5 秒，且收到接受反馈；单段上限 60 秒。其他轴偏移 >0.25°、越运动包络、反馈超时/报警等即中止。厂商结果 Bool 没有命令 ID，因此禁止其他客户端/示教器同时发送命令；脚本还会检查 ROS MoveJ 发布器/订阅者数量。

Ctrl+C 在运动中会请求停止并记录停止应答/静止性；异常后不自动回零或返回基线。独立终端可请求：

```bash
bash /home/ww/realman_ws/tools/joint_demo.sh stop
```

网络停止无法取代实体急停；如停止未确认，现场人员处理，不要再次运行以强行返回。

## 三、记录位置与本轮验证结果

每轮新建 `records/joint-demo-日期时间/`，可用 `--output /绝对路径/新目录` 指定（已存在则拒绝覆盖）。

| 文件 | 内容 |
|---|---|
| `events.jsonl` | 参数、时间、原始 TCP 回复、ROS 反馈抽样、模型哈希、目标、碰撞检查、命令、应答、到位与异常 |
| `summary.json` | 最终状态、基线、轴列表、每段到位记录 |
| `arrivals.csv` | 各轴 out/return 耗时与六轴最大角度残差 |
| `controller-dh.json`、`model/` | 本轮控制器参数快照和硬件专用 URDF |
| `collision-request-axisN.json` | 可重复运行的离线碰撞检查输入 |

`result=selected_axes_pass` 且每个所选轴都有 out/return 两行，才算脚本执行通过；还需人员逐轴观察 RViz 与实机姿态方向一致、无异常。`preview_pass` 绝不等同于运动通过。

本轮只读验证：`records/joint-demo-preview-check-20261111-v2/summary.json` 为 `preview_pass`；执行标记 false、无到位/运动记录；轴1目标 88.656°→83.656°，裸臂 501 个离散状态检查通过。FK/控制器约 0.00475 mm、0.0522°。首次预览的 ROS 浮点字段错误已修复，原失败记录保留。混合 RViz 布局在当前 WSLg 中会段错误；模型与相机拆成两个 RViz 窗口，目标坐标轴用 MarkerArray。输入确认接受 `GO`/`go`，其他输入记录后退出；此前小写 `go` 被大小写敏感检查拒绝（in_flight=false），没有发送运动命令；现已接受两种大小写。TCP 消息过滤的 4 项离线测试通过：异步消息/拆包、断连、超时、无关消息上限。本轮没有验证六轴真实运动或整轮巡检。

## 四、下一节点：复现现场拍摄巡检并比较 RM4D 先验

关节手动验收通过后进入以下节点，当前不自动启动任务：

1. 冻结任务输入：核对 `realman_ws/reaman-inspection/ros2_ws/src/inspection_pkg/config/waypoints.yaml` 中 Home、巡检点1、巡检点2-ID2 与现场实际轮次。文件只有两个巡检点，不能仅凭它声称已复现完整历史流程。检查旧 `inspect_run.sh`、`params.env` 的硬编码路径、自动 Home 和服务副作用，改为显式实机配置。先验证相机当前手眼外参及标记尺寸（ID14/8/2均50mm）；optical 坐标的 PnP 正常不等于 base 坐标已标定。
2. 先打通只规划链：当前关节反馈 → 完整硬件模型/场景 → 目标相机姿态变换为控制器 Link6 目标 → IK → MoveIt/OMPL 全路径碰撞与时间参数化。验收执行适配器的 FollowJointTrajectory→官方 rm_control/SDK 通道、真实反馈/到位/停止/断流监控；本 demo 的直接 MoveJ 通过不能替代该链路。
3. 解决旧地图模型差异再接入：现有百万地图是标准 Link6 d6≈144mm，现场控制器≈166.8mm；旧 `reachability_prior_service.py` 按标准模型指纹和 FK 验收，不能原样直接接现场。保持旧图，通过查询层明确标准/控制器法兰变换，旧样本只作关节种子；最终全 6D IK、碰撞与路径都用硬件模型。也可利用原始关节样本重算硬件模型 FK/索引，无需立即重新随机采样。相机/基座外参在查询层转换，不能偷偷改地图指纹绕过校核。末段变长后的自碰撞必须重新检查。
4. 同起点、同目标、同场景、同规划器、同预算做无执行 A/B：原流程 MoveIt；增加 RM4D 种子查询后仍走相同 IK/OMPL。保留当前姿态 IK 种子作为共同基线，避免初值选择偏差。空单元标未知并 IK 兜底。冻结独立测试点，不把真值关节泄露给求解器。
5. 现场执行 A/B：两分支均完整规划去程，低速、逐段确认后执行；实测到位后采新鲜 RGB/原始深度/CameraInfo/ArUco并存图。回程沿现场策略复用去程轨迹，只有 CANFD 透传、时序和故障停止单独验收后才启用；不要把终点无碰撞当作路径安全，也不要让两个分支执行策略不同。
6. 分层 CSV：地图查询耗时/候选数/4D命中、IK次数/6D合格数、碰撞通过率、OMPL耗时/成功、轨迹长度/预计时长、实际执行/到位、拍照/重试、去程总耗时与整轮耗时。汇报重复试验 p50/p95。高四维候选召回不是完整6D、路径或任务成功率；失败区分未解出/碰撞/执行/感知。只有同等安全与成功率下的去程总耗时改善，才支持实机加速结论。

本轮先保留既有地图和数据，不扩采；先用上述对照判断瓶颈是查询、IK、规划、运动还是感知。若固定关节目标已给定，几乎不需要 IK，此时先验地图很可能不产生收益，应补充相机视点位姿任务来评估其真正作用。
