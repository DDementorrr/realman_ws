# A2W 与 RM65B 协同规划及仿真集成规划

日期：2026-11-10  
状态：规划稿；尚未导入宇树模型或策略，尚未修改机器人描述/控制器，也未连接任何实机。

## 结论

**采用分层混合控制作为目标架构：** MoveIt 2 / OMPL 负责 RM65B 的目标位姿 IK、碰撞检测和机械臂轨迹；底盘站位与移动路径由上层规划器决定；A2W 的站立、步态稳定与关节闭环由通过 A2W 实机验证的宇树控制栈或匹配的策略负责。两种控制器不应同时直接写同一组底盘关节。

现阶段先实现传统的高层站位/速度接口和固定站位机械臂规划，不应把未经核实的 RL 模型直接作为整机控制器。RL 可作为后续 A2W 步态控制候选；策略输出常是关节位置/力矩，不等同于可直接调用的速度、姿态或路径跟踪 API。应在其外层保留 ROS 2 命令、状态、限幅、超时和停止监督器。

**仿真分工：** 主集成环境使用仓库已锁定的 Ubuntu 22.04 + ROS 2 Humble + Gazebo Harmonic + MoveIt 2，验证多机器人描述、TF、机械臂碰撞场景、ros2_control 和 ROS 接口；A2W 专用 RL 训练及策略评估采用官方 Unitree RL MJLab / MuJoCo 资产（或在型号和模型核验通过后评估 Unitree Isaac Lab）。MuJoCo 与 Gazebo 之间做策略 sim2sim 的独立验证。Gym 是环境/API范式，不是与 Gazebo、MuJoCo 并列的物理引擎。

没有一个仿真器能同时替代 MoveIt 规划验证和 RL 步态训练验证。不要为获得“单一仿真器”而假设策略可直接迁移。

## 对现有资料的核对

用户粘贴文本包含相互冲突的陈述，不能整体作为官方事实。2026-11-10 核对可见官方 GitHub 仓库当前默认分支：

| 资源 | 核对结果 | 规划含义 |
| --- | --- | --- |
| [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2/tree/aaf69cb56c9d5ed63d8b284008ec3a8ab999bec1) | 仓库有 `example/a2/sport` 和 `include/unitree/robot/a2/sport`。SDK A2 接口存在。 | 证明有 A2 通信接口，不自动证明 A2W 完整兼容、具有仿真后端或 ROS 2 支持。须依据具体 A2W 固件/开发指南确认。 |
| [unitree_ros2](https://github.com/unitreerobotics/unitree_ros2/tree/668d1ec5a05d1c38d3306bdca7d59f2ba3581a88) | README 明列 SDK2 / ROS2 兼容机型 Go2、B2、H1；未明列 A2/A2W。 | 不把该仓库当成已经提供 A2W ROS2 官方适配的证据。A2W 的 ROS 接口可能要通过 SDK2、官方接口/消息或自建 adapter 补齐。 |
| [unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym/tree/276801e46c5d433564f24658bac64f254b7d2d4b) | README 当前列 Go2、G1、H1、H1_2；默认 task 和部署 YAML 未发现 A2W。 | 粘贴文本将该仓库描述为有 `--task=a2w` 与一键 MuJoCo sim2sim，和该提交的可见仓库内容不符。 |
| [unitree_rl_mjlab](https://github.com/unitreerobotics/unitree_rl_mjlab/tree/1425b15f73bd4095f0df53709d7c389c3eb9e790) | README 列 A2 速度任务；仓库含 A2 资产、训练配置和 A2 部署配置。没有据此确认 A2W。 | A2 策略/模型是值得评估的起点，但 A2 与 A2W 的轮足结构、执行器映射、质量/惯量、观测/动作和固件接口需逐项比对，不可直接称为 A2W策略。 |
| [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco/tree/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d) | 当前仓库有 A2 MuJoCo 模型。 | 是候选策略仿真/部署基准；检查到 A2 目录不证明有 A2W 配置，也不证明与 Gazebo 的现成 ROS/MoveIt 联合仿真。 |
| [A2W URDF 及扩展坞模型](https://support.unitree.com/home/zh/developer) | 用户提供资料提到官方支持页 ZIP，但本次未下载或检查其具体版本、模型文件和许可证。 | 导入前需固定来源、下载日期、校验和、型号（A2/A2W/扩展坞）及配套网格。扩展坞可能改变机械臂基座到机身及整机质心的变换。 |

以上是对指定仓库当前可见内容的快照，不保证上游后来未变。许可证、型号兼容、A2W 到底使用 A2 RL policy 还是另一个型号专用模型，都需按下载包和实际硬件版本复核。不要按二手摘要去改写限位、惯量或关节映射。

## 为什么先选传统接口、保留 RL

- **移动底盘路径**：检查 Nav2 或自建底盘规划输出是否为 A2W 支持的速度/导航命令。MoveIt 不负责四足/轮足导航。
- **机械臂路径**：当前 MoveIt 负责已加载的 RM65B 规划组。加入 A2W 后，规划组仍应只有 RM65B 六轴臂；底盘位姿通过共同的 `map/odom/base_link` TF、站位候选和规划场景变换连接。
- **站位协同**：最小可验证解耦方案是在离散站位上做“选择底盘站位 → 更新机械臂基座世界位姿/场景 → MoveIt IK与规划 → 失败则尝试下一个站位”。有需要再加连续 whole-body optimization，不把底盘与手臂伪装成一个普通固定基座机械臂规划组。
- **机身姿态**：将姿态当作规划状态/约束和稳定性指标；先验证站立时小幅静态姿态对 IK、碰撞和整机稳定裕量的影响。不要让 RL policy 为满足手端姿态自行大幅改变身体姿态，除非动作语义、稳定性边界和策略训练分布均已确认。
- **RL 位置**：RL 适合需要鲁棒接触、地形适应和高频闭环的运动控制研究；部署必须匹配 A2W 的策略模型、输入归一化、关节顺序、控制周期、PD 参数、状态估计及安全模式。上位机只发经过验证的高层命令，不应绕过厂商保护直接写低层关节命令。

目前 A2W 的 ROS2 上层高层控制是否可直接复用 `sport_client`，需要查对应 A2W 官方手册/SDK版本及模式要求；“SDK2 有 A2 sport client”本身不能推出“该高层API支持 Gazebo”，也不能推出 RL 输出动作与 SDK sport command 同构。

## 仿真器取舍

| 选项 | 用途 | 对本项目判断 |
| --- | --- | --- |
| Gazebo Harmonic | ROS 2 / ros2_control、多机器人、TF、传感器、场景和 MoveIt 执行闭环 | **主集成仿真器**。本仓库已锁定 Humble + Harmonic 与 `gz_ros2_control` 构建方式。A2W 的轮足执行器、接触和控制 plugin 尚须适配。 |
| MuJoCo / Unitree RL MJLab | A2 / 候选 A2W 模型策略训练、回放、sim2sim 和快速动力学迭代 | **RL 仿真器**。先看 A2 的现成资产与策略；确认 A2W 几何/执行器差异后再决定复用或重训。不是当前 ROS MoveIt 主执行仿真器。 |
| Isaac Gym / Isaac Lab | 大规模并行训练及官方特定工作流 | 可作为后续选项；粘贴的旧仓库/示例不能证明当前 A2W 任务已经可用。需先核实 A2W task、驱动、许可证、GPU/系统兼容和 sim2sim target。 |
| Gym | 环境/agent API 层 | 不是物理引擎。策略训练环境可以用 Gym 风格 API，物理仍由 MuJoCo/Isaac 等计算。 |
| Gazebo + 传统控制 | 行走、站立、速度命令和 ROS integration 的可解释基线 | 适合先建立可控基线，但 `unitree_guide` 当前资源不能因此视为 A2W/Harmonic 现成适配。避免未经验证移植 Go1 控制参数。 |

建议先做**离线同一控制命令接口**：`BaseCommand`/`BaseState` 由导航或站位协调器使用，后端分别接 Gazebo mock controller、MuJoCo policy runner、以后经授权的真实 Unitree adapter；不把 SDK2 链路直接塞进模拟器。为 sim2sim 对齐坐标系、控制周期、命令限幅、关节顺序、延迟、摩擦/接触、传感器噪声和状态估计，并按同一轨迹集对比跟踪误差、跌倒率、限幅触发和恢复能力。

## 分阶段计划与验收门

### 阶段 0：冻结型号与来源

1. 获取并记录确切 A2W 型号/代次、控制主机和固件版本、扩展坞/机械臂安装形式。
2. 从官方支持页下载该型号 URDF、网格、安装座/扩展坞模型与手册；保存 URL、日期、SHA256、许可证，不编辑 upstream 原件。
3. 查验每个关节名称、顺序、类型、限位、轴、零位、轮/足执行器、传动、质量/惯量、碰撞几何、IMU/odom frame；将 A2 与 A2W 差异列成表。
4. 核实官方 SDK2 A2W 适用性、sport API 的命令语义和 debug/运动模式约束；索取/定位 A2W 官方 ROS2 接口或明确记录接口缺口。

**出口条件：** 型号和模型文件可复现、运动学/质量与手册核对通过、关节索引映射和命令单位均有证据。未满足时仅继续静态 URDF 可视化，不构建可执行 controller。

### 阶段 1：ROS 2 描述和静态集成

1. 将官方只读资产放入适当上游归档，另建项目适配包；符合本仓库 AGENTS 约束，不把官方源码塞进项目自建 `src/`，不覆盖既有 RM65B 描述。
2. 建立 `a2w_description`、`a2w_gazebo`/接口包和一个 `combined_description` 或明确组合 launch。定义唯一 `world/map → base → A2W body → arm_mount → RM65B base_link` 链。
3. 固定法兰/手眼相机外参、扩展坞碰撞几何和质量/质心参数。未知值在配置标注待测，不猜测。
4. RViz 检查双机器人 TF、关节状态、网格尺度、碰撞模型。完成包级 xacro/URDF 检查与 MoveIt SRDF self-collision matrix 审查。

**出口条件：** 无 TF 重名/环、关节轴与限位可查、RM65B 的基座变换方向正确；Gazebo 与 MoveIt 使用同一关节状态来源契约。此阶段不发运动命令。

### 阶段 2：Gazebo Harmonic 传统控制基线

1. 给 A2W 每个执行器配物理参数、控制接口和 ros2_control controller；从小步态/滚动/站立行为开始。
2. 先以关节级控制验证 actuator order、状态反馈与力/速度/位置限制；再实现速度命令 adapter/FSM 或官方可用的仿真等价接口。
3. 加入质心、接触、关节力矩/速度限制和站立稳定监控。将机械臂和底盘碰撞几何加入 PlanningScene，底盘移动时同步更新场景/TF。
4. 用多个固定底盘站位完成 RM65B 单点 IK、无碰撞规划和 Gazebo controller 执行；随后测试站位间规划失败/退回与动态碰撞场景。

**出口条件：** Gazebo 实际关节反馈作为唯一状态真值；底盘和机械臂各控制器不争用资源；规定的站立、速度命令和机械臂规划测试可重复通过。RViz 动画不作为通过依据。

### 阶段 3：站位协同规划

1. 定义任务输入：目标观测位姿、允许底盘区域/朝向、机身姿态范围、腕相机视点要求、机械臂碰撞/关节状态。
2. 先枚举可达域候选站位和有限姿态；对每个候选应用底盘到机械臂基座外参，调用 MoveIt IK/规划、完整碰撞检查，并计算底盘代价、关节裕量、可操作度、稳定/姿态代价。
3. 选择最优可行站位，分层执行：底盘到位和稳定确认 → 场景/TF刷新 → 机械臂规划和执行。每层失败需停止后续层并保留诊断。
4. 评估腕相机目标重观测和地图先验如何改变候选筛选；地图空单元按未知而不是不可达处理。

**出口条件：** 在独立任务点和不同底盘起点上报告规划率、时间、碰撞拒绝和控制执行结果；能够尝试备选站位，不以单一成功样本说明全身协同已解决。

### 阶段 4：A2 策略/候选 A2W 策略评估与 sim2sim

1. 先检查 `unitree_rl_mjlab` A2 当前策略任务和 A2 模型；获取候选 A2W 官方模型后做 URDF/SDF/MJCF 几何与关节映射差分。
2. 将训练策略固定版本、权重散列、观测/动作定义和部署配置。评估模型是否真为 A2W 训练，而非只在 A2 资产上可以加载。
3. 在 MuJoCo replay 测试静止、低速直线、旋转、方向切换、坡地/扰动及命令变化；保存跌倒率、跟踪误差、峰值关节量、动作饱和和恢复数据。
4. 把同一 ROS `BaseCommand` 记录回放到 Gazebo policy adapter；策略推理节点消费 Gazebo 的传感器/状态，产生 joint targets，由 Gazebo 控制器执行。不要在 Gazebo 中调用 SDK2 去控制实体，也不要让 RL 与传统 controller 同时写关节。
5. 对比 MuJoCo 与 Gazebo 的模型、控制率、延迟、传感器、接触/摩擦和状态估计；出现策略失稳时先判定 sim mismatch，不能用调 ROS 频率掩盖动力学不一致。

**出口条件：** A2W 型号专用资产和策略语义确认；两仿真在规定命令集上有可接受跟踪差异和无失控记录；由机器人控制/安全负责人审阅。通过此门仍不等于实机授权。

### 阶段 5：将 RL 控制并入协同系统

仅在阶段4后，把 Gazebo 中经过验证的策略 backend 接到与传统控制相同的高层 `BaseCommand`，保持 MoveIt 仍只输出机械臂轨迹。全栈执行前添加状态机：底盘稳定/制动、机械臂安全姿态、场景同步、规划执行、故障停机。先锁住底盘验证臂，再锁住手臂验证底盘，最后做交替而非同时运动；若需同时运动，另立 whole-body controller/优化问题和稳定性验证。

## 工程结构建议

保持现有 RM65B 包和接口不变，增加独立适配边界，概念结构如下（非当前已存在目录）：

```text
upstream/unitree_a2w_description/     # 官方冻结资产，只读
src/robot_a2w_description/            # 项目xacro/安装关系适配
src/robot_a2w_gazebo/                 # Harmonic物理/控制器适配
src/unitree_base_interfaces/          # 稳定的ROS命令、状态、故障接口
src/unitree_base_adapter/             # Gazebo传统、MuJoCo/RL adapter；后续才有实机adapter
src/combined_robot_bringup/           # 统一TF/场景/MoveIt/控制器编排
```

官方 A2/A2W 资产与协议可许可范围需在归档前确认。现有工作区还有 WSL D435 USB 流不稳定的问题；相机可作为后续传感器适配单独验收，不应成为阶段0/静态模型阻塞点，也不能用未稳定相机开始移动底盘任务。

## 当前建议决策

1. **控制选择：** 近期用传统、可审计的高层站位/速度控制接口搭建协同规划基线；长期采用“高层任务/站位规划 + A2W 经过实测的底层控制，可选RL策略”的混合架构。现在不能断言 A2W 已有现成 RL 策略可直接部署。
2. **仿真选择：** Gazebo Harmonic 作为当前 MoveIt 主集成与联合执行仿真；Unitree RL MJLab/MuJoCo 作为 A2 现成策略研究基准和未来 A2W 模型确认后的策略仿真；sim2sim 作为独立验收工作，不宣传为一键现成。
3. **最近下一步：** 获取 A2W 官方 URDF/扩展坞包及实际型号/SDK版本，做文件哈希和 A2↔A2W 结构对照；对照完成后再选择“复用 A2 策略、微调/重训 A2W 策略、或暂时只做传统控制”。

## 官方来源快照

- [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2/tree/aaf69cb56c9d5ed63d8b284008ec3a8ab999bec1)：A2 sport 客户端与示例。
- [Unitree ROS2](https://github.com/unitreerobotics/unitree_ros2/tree/668d1ec5a05d1c38d3306bdca7d59f2ba3581a88)：README 描述支持机型和消息接口。
- [Unitree RL Gym](https://github.com/unitreerobotics/unitree_rl_gym/tree/276801e46c5d433564f24658bac64f254b7d2d4b)：检查传统 Isaac Gym 项目的任务范围；当前列出的任务不含 A2W。
- [Unitree RL MJLab](https://github.com/unitreerobotics/unitree_rl_mjlab/tree/1425b15f73bd4095f0df53709d7c389c3eb9e790)：A2 RL 资产、速度任务和部署配置。
- [Unitree MuJoCo](https://github.com/unitreerobotics/unitree_mujoco/tree/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d)：A2 MuJoCo 资产。
- [Unitree 开发者支持页](https://support.unitree.com/home/zh/developer)：A2/A2W 官方手册与下载资源入口；需从实际 A2W 产品页确认型号包和版本。
- [Gazebo Harmonic 文档](https://gazebosim.org/docs/harmonic/ros_installation/) 与 [MoveIt 2 文档](https://moveit.picknik.ai/main/index.html)：当前 ROS 2 / 规划集成基准。
