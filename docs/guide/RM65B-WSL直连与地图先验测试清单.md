# RM65B：WSL 网线直连、地图先验与实机测试清单

> 工作空间已于2026-11-12合并；当前目录与命令见[统一工作空间指南](统一工作空间与实机仿真隔离.md)。以下现场状态按原记录日期理解。

日期：2026-11-05。适用：标准 Link6、裸臂 base_link→Link6 地图；现有巡检工程 `reaman-inspection/`。本轮只读检查主机网络，离线查图、IK 与 Gazebo 仿真，未向机械臂发包、未启动硬件驱动。

**可以把地图作为巡检的候选/IK 初值服务调用；当前尚不能称为已完成实机接入或已证明整轮巡检提速。** 当前历史点位上，当前关节初值已经很有效；推荐先用它，再按需查图，不每次强制先查图。地图不取代完整残差、有效关节限位、当前工具/场景碰撞、路径和执行反馈。

Windows 主机端交接：[主机 agent 环境检查、网络与 USB/IP 配置清单](RM65B-Windows主机Agent接入清单.md)，含可直接粘贴给 agent 的任务、管理员步骤、日志与回滚。

## 当前资源与缺口

| 环节 | 现场只读/源码核对结果 | 剩余工作 |
| --- | --- | --- |
| Windows/WSL | WSL2 kernel `6.18.54.1`、WSL 3.0.3，Windows build 26200；目前 WSL eth0=`172.19.195.164/20`，网关 `172.19.192.1`，NAT | 需接线、配置设备网段、验证 TCP 与反向 UDP；尚未改 `.wslconfig` |
| 物理网卡 | Windows Realtek GbE 状态 `Disconnected`，地址 `169.254.1.96/16` | 网线 link Up；设备口改为与控制器相同的 /24，设备口不设置默认网关 |
| 设备地址 | 当前 `params.env` 是 `ARM_IP=192.168.124.18`、`UDP_IP=192.168.124.101`；旧文档还出现 `.100/.164`，官方默认配置是 `192.168.1.18/.10` | 以控制器当前设置与本机实际地址为准，不能把官方默认或旧文档当现场值 |
| 官方软件 | 已复制所需官方包到统一目录 `~/realman_ws/src/realman_rm65`，仅向副本应用部署 driver 补丁，6 包编译通过 | 新终端 source 独立硬件环境；默认地址未替现场改写；驱动及 TCP/UDP 仍待接线验收，upstream 保留 |
| 巡检工程 | 当前克隆 HEAD `23af4005736be20574f3e7247e6365758d32ead9`；任务包副本在独立硬件环境编译通过 | 原部署工具的 `/root/ros2_ws` 路径未批量改写；完整任务启动及现场版本仍需核对 |
| 相机/标定 | 同级硬件环境已源码构建 SDK 2.58.3（RSUSB）与 ROS wrapper 4.58.3；D455 参数/手动启动脚本已提取 | Windows usbipd-win、WSL udev 权限与 USB/IP attach 待执行；真实图像流、独立标定精度及支架碰撞外形待核验 |
| 地图 | 百万样本、原始 q/pose、两索引仍保留，源指纹检查通过 | 模型只含裸臂，不包含相机外壳、安装座、夹爪/负载、地面/环境 |
| 可调用初值服务 | 新增 `scripts/reachability_prior_service.py`，使用标准 `GetPositionIK`；隔离仿真测试通过 | 尚未修改/发布现场 `align_node` 来调用该接口；只读影子调用后才能切换 |
| MoveIt 执行 | 本地仿真 `rm65_arm`→`rm65b_arm_controller` 已测试 | 实机使用 `rm_group`→`rm_group_controller/follow_joint_trajectory`→`rm_control`→CANFD，不能把仿真控制器名直接复制 |
| 实机动作完成/停止 | 官方 `rm_control` 源码存在 cancel/stop 逻辑；完成回调主要反映插值发送流程结束 | 必须实测停止、断流、到位、报警、动作取消和实际关节反馈；不能把 action success 视为完整物理到位 |

不要在顶层 `src/` 混入部署克隆。准备实机依赖时另建 isolated hardware overlay/容器，复原锁定官方基线与 `vendor_patches/ros2_rm_robot_local.patch`，保留现有仿真 install 与 upstream。x86_64 使用 x86 SDK，不复制 Jetson 的 arm64 二进制。**本轮没有启动安装后的硬件节点。**

## 真实巡检与 MoveIt 两条链

当前归档部署快照的巡检链（不代表所有现场版本）：

```mermaid
flowchart LR
 A[inspect_run / run_target] --> B[plan_best_pose 枚举相机候选]
 B --> C[base 到 Link6 位姿]
 C --> D[MoveIt compute_ik KDL]
 D --> E[关节评分及约束]
 E --> F[rm_driver MoveJ 或既有低跟随 CANFD]
 F --> G[真实关节/速度/报警反馈]
 G --> H[align_to_target 图像闭环]
 H --> I[snap_measure]
 C -. 可选查询 .-> M[reachability compute_ik 当前初值优先/地图回退]
 M -. 返回IK解 .-> E
```

`plan_best_pose` 服务**默认 `plan_execute=True`，规划后会发 MoveJ**。只做实机影子评估时必须在启动参数中设置 `plan_execute=false`，并现场检查 `ros2 param get /align_node plan_execute` 的实际节点名和值；不要因服务名带 plan 就直接调用。`inspect_run.sh` 一开始会回 Home，不能当只读连接测试。

另一条是用户希望比较的整轨迹链：

```text
A 原生：相同目标位姿 → MoveIt/KDL 内部目标采样 → OMPL → 审核 → ExecuteTrajectory
B 先验：同目标位姿 → 地图种子 → 同一个 /compute_ik KDL 精修 → 同一个 OMPL → 审核 → ExecuteTrajectory
C 对照：同目标位姿 → 当前关节种子 → 同一个 /compute_ik KDL 精修 → 同一个 OMPL → 审核 → ExecuteTrajectory
实机 ExecuteTrajectory → rm_group_controller/FollowJointTrajectory → rm_control → CANFD → 控制器
```

B 对 A 的差异包含“外部 IK 后关节规划”这一结构改变；只有再与 C 比较，才能识别地图本身的增益。当前快照另有 MoveIt→rm_control→CANFD 的接近/撤退实测（详见下方版本说明），但仍不能替代本机新连接后的执行链验收。MoveJ 给定终点后控制器自身生成的路径也不必等同于 OMPL 已检查的路径，不能拿 OMPL 路径替控制器 MoveJ 全程背书。

## 已完成的同级硬件软件准备

详见 [独立硬件环境 README](RM65B硬件操作.md)。本轮未将官方源码移出原归档，采用复制后合并到统一工作空间并记录来源/散列的方式，避免破坏现有仿真模型和百万地图身份。

```bash
# 新终端，只 source 硬件环境，不叠加 realman_ws/install
source /home/ww/realman_ws/source_hardware_env.sh
bash /home/ww/realman_ws/tools/verify_offline.sh
```

D455 的连接方式为 USB3 → Windows usbipd → WSL RSUSB SDK → realsense2_camera → 图像/深度/CameraInfo → 标定 TF → 巡检视觉节点，与机械臂以太网链独立。配置与手动启动入口在 `~/realman_ws/config/d455_deployed.yaml`、`tools/start_d455_manual.sh`；相机尚未启动。Windows 管理员安装/bind、WSL udev 规则步骤见上述 README。SDK/ROS 包已补充不等于 USB 带宽、相机帧率或标定已实测。

## 现场流程与归档版本的差异

用户说明：现场去程经 MoveIt 检查路径，回程复用去程轨迹并 CANFD 透传。当前归档 `23af400...` 包含 MoveIt 接近/撤退执行实验（`inspection_pkg/docs/改进清单.md:566–620`），但其后记录采用自己生成的关节直线 CANFD；`运动控制说明.md:12,42` 称 MoveIt 主要选位姿，`tools/run/_canfd_goto.py:15` 也说明不用 OMPL 执行。本轮未找到生产脚本加载/反转去程缓存轨迹的实现，因此保留为**现场版本/阶段待对齐**，不能把当前快照推及用户所述全部现场流程。

记录中的“没有障碍物模型”只说明缺少环境碰撞模型，不单独证明 MoveIt 关闭自碰撞。`align_node` 的 `avoid_collisions=False` 是特定 IK 请求属性，不能推论其他路径调用也关闭了碰撞。若确实复用同一条已验轨迹的反向几何路径，在模型/工具/环境不变时可复用其几何碰撞结果；仍需核对新起点、时标、速度/加速度与执行跟踪。重新生成当前→终点的关节直线并不等价于反向复用原轨迹。

## 网线与 WSL 操作清单（现场手动执行）

### 1. 接线前与地址确认

1. 固定机械臂基座；独立确认硬件急停可用，清空运动区域。此阶段不运行 `start_stack.sh`、`inspect_run.sh` 或 RViz Execute。
2. 在控制器/示教器读取当前 IP/掩码、型号/标准 Link6、工具/TCP/work frame、软限位、负载和报警，保存只读快照。部署文件记录的 `192.168.124.18` 仅是历史配置，尚未在本机验证。
3. 网线直连本机设备网口，Windows PowerShell 查看：

```powershell
Get-NetAdapter | Format-Table Name,InterfaceDescription,Status,LinkSpeed
Get-NetIPAddress -AddressFamily IPv4 | Format-Table InterfaceAlias,IPAddress,PrefixLength
```

如果确认臂仍是 `192.168.124.18/24`，在 Windows“以太网 → IPv4”设置主机为 **`192.168.124.101/24`**（须确认无地址冲突），此口网关/DNS 留空，Wi-Fi 保留默认上网路由。不要把设备口桥接到四足控制网，也不要给 /16 掩码；当前只连接机械臂。

### 2. 让 WSL 收到控制器 UDP

TCP 出站可经 NAT/Windows 路由到网口；机械臂主动向 `UDP_IP:8089` 推状态是另一条方向。当前 WSL 的 172.19 私网 IP 不在设备网段，**不能简单填写为控制器的 udp_ip**。TCP 成功也不证明 UDP 可用。

优先评估 Windows 11 / 当前 WSL 支持的 **mirrored 网络模式**。这是操作系统网络共享，不是把 PCIe 网卡裸设备直通给 Linux。官方文档：[WSL networking](https://learn.microsoft.com/en-us/windows/wsl/networking)、[高级设置 .wslconfig](https://learn.microsoft.com/en-us/windows/wsl/wsl-config)。

手动备份 `%UserProfile%\.wslconfig`，在原有 `[wsl2]` 节下添加，而非覆盖已有 CPU/内存配置：

```ini
[wsl2]
networkingMode=mirrored
firewall=true
```

保存所有 WSL 工作、停止节点/采样后，在 Windows 执行 `wsl --shutdown`，重新进入 WSL。此命令会停止**全部** WSL 分发实例；不要在运行任务时使用。

管理员 PowerShell 为实际机械臂源地址建立 UDP 8089 的最小入站规则（地址以现场为准，不关闭整个防火墙）：

```powershell
New-NetFirewallRule -DisplayName 'RM65 UDP8089 from arm' -Direction Inbound -Action Allow -Protocol UDP -LocalPort 8089 -RemoteAddress 192.168.124.18
New-NetFirewallHyperVRule -Name 'RM65-UDP8089' -DisplayName 'RM65 WSL UDP8089' -Direction Inbound -VMCreatorId '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -Protocol UDP -LocalPorts 8089 -RemoteAddresses 192.168.124.18
```

这是现场待执行清单，本轮没有改变 Windows 地址/防火墙/WSL 模式。镜像网络仍需实测 VPN/TUN、Windows/Hyper-V 防火墙和端口占用。当前 Windows 有 `Meta Tunnel`，设备网段需直连路由，必要时在其策略中排除此网段。

若 mirrored 无法可靠接收状态，优先在原部署 Linux/Jetson 上继续运行硬件驱动及执行，用本机离线评估/规划；或使用原生 Linux。NAT 下单做 `netsh interface portproxy` 不能转发 UDP；不要用只转 TCP 的方案宣称 200 Hz 状态链已接通。用户态 UDP relay 是待专项测试的备选，会额外引入丢包/抖动，不作为默认运动控制方案。

### 3. 先测只读 TCP，再验 UDP 回程

Windows（现场确认后）：

```powershell
Test-NetConnection 192.168.124.18 -Port 8080
```

WSL（本脚本默认只列本机接口；带 tcp-state 才会发一条只读状态请求）：

```bash
cd /home/ww/realman_ws
python3 scripts/check_rm65_connection.py
ip route get 192.168.124.18
python3 scripts/check_rm65_connection.py tcp-state --arm-ip 192.168.124.18
```

验收：路由通过正确设备口，TCP 返回控制器状态 JSON，角度/单位/报警与示教器对齐。ping 可辅助诊断，不能替代 API 与回传验收。

若控制器已配置向该主机推送状态，可被动监听：

```bash
python3 scripts/check_rm65_connection.py listen-udp \
  --arm-ip 192.168.124.18 --bind 0.0.0.0 --port 8089 --seconds 30
```

它不修改控制器的 UDP 配置；若没有既有推送，零包不能直接说明网络失败。需由现场通过控制器或经核验 driver 配置推送目标，配置后再测试。监听结束释放 8089，再启动官方 driver，避免端口争抢。期望与配置 `udp_cycle=5 ms` 一致的约 200 Hz、来源正确、报文完整；保存频率及 max/p95 间隔，再在 CPU 负载下重复，WSL 不提供实时性保证。

### 4. 硬件软件 overlay 与反馈验收

- 准备独立硬件环境后确认 `ros2 pkg prefix rm_driver`、`rm_control`、`inspection_pkg` 能找到，且 SDK 架构正确、补丁内容一致。部署启动脚本硬编码 `/root/ros2_ws`，需在原容器中复原或在项目适配层显式改路径，不能直接在当前工作区运行。
- 设置且记录整个实机栈相同的 ROS domain（例如与原部署一致的 42）；与仿真 domain 86 隔离。确保机器人状态、controller/action、TF 各只有一个实际来源，无 `deployed_sim_bridge` 或 Gazebo 发布者混入。
- 当前官方 launch 从安装目录 YAML 读 `arm_ip/udp_ip/tcp_port`；`ros2 launch ... arm_ip:=...` 未必传入 driver。优先使用现场已核验 `params.env` 注入方式，启动后 `ros2 param get` 核对实际值。driver 启动会调用配置 UDP 推送的 API，**不是纯只读过程**，须在完成前面网络验证后进行。
- 只起反馈层，先不发运动命令。记录 `/joint_states`、`/rm_driver/udp_joint_speed`、`udp_joint_error_code`、`udp_joint_en_flag`、TF 与时间戳；核对 6 轴顺序、ROS rad 与 SDK degree、零位/正向/法兰定义，静止时 FK 对齐示教器（注意当前工具/基坐标）。
- `/joint_states` 来源是实机时，`use_sim_time=false`，不能有 `/clock` 依赖。反馈丢失/报警/未使能应阻断执行；软件停止、action cancel 和硬件急停分别实测，不能互相替代。
- `rm_control` 对轨迹重新样条插值后发送 CANFD，WSL 下的定时抖动、插值后的限位/路径、取消后的停止、驱动掉线与动作到位需单独 commissioning。原巡检 CANFD 的领先量经验值也不自动适用于 MoveIt 时序发送。

### 5. 分级执行实际巡检对照

1. **只读影子阶段**：采集原任务的当前关节、目标相机位姿、有效外参/场景与输出。保持 `plan_execute=false`，并离线回放，A/B/C 不发运动。先测地图命中、候选数量、KDL 调用数、残差/限位/碰撞、OMPL 结果、总规划时间。
2. **低速单段阶段**：先按已验收通路复测 Home→巡检点1，之后才测其余段。A/B 使用同一真实起点、目标、速度/加速度、工具、场景和终点容差。每次重新观察实际起点，不使用上次命令关节充当反馈。
3. **整轮阶段**：沿原巡检顺序回放相同候选/视点集。记录目标搜索、IK、路径、执行、静止等待、图像对准、拍照各段耗时及失败原因。地图不改标记尺寸、拍摄距离、像素误差阈值或等待条件来“加速”。
4. 将“与原生 MoveIt 比”的收益及“与当前种子 KDL 比”的增量收益分别报告；将硬件运动时间与规划时间分开。以相同失败集合、同时间/次数预算比较；空格回退 IK，IK 未解出保留未知，不硬删目标/站位。

对于相机目标，调用方先做：`base_T_flange = inverse(world_T_base) @ world_T_camera @ inverse(flange_T_camera)`。当前只读服务只接收 **base_link→Link6**，拒绝其他 frame；不得把 camera_link 和 optical 目标混用。外参变化可复用裸臂图，碰撞工具模型必须同步更新；臂几何/有效限位变更则使用原始 q 重算新地图。

## 本轮测试与推荐

完整历史数字、CSV/图和仿真执行见 [规划执行对照报告](../build-reports/2026-11-05-RM65B巡检点位地图先验与MoveIt对照.md)；新增更广范围独立目标/起点及静态障碍实验见 [随机验证报告](../build-reports/2026-11-05-RM65B随机可达位姿对照与硬件环境准备.md)。结论：**先保留当前初值，失败或大范围候选搜索时再按需查图；不全局扩采。** 当前不承诺整轮巡检提速，尚未连实机，也未验收实机 MoveIt 执行链。已验证任务的历史点位有助于受控回放，但历史安全记录不能代替本次网络、工具、场景和执行通道的验收。
