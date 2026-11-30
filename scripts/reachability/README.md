# RM65B 基座—法兰离线可达性地图

已完成标准 Link6 百万采样全量验收、索引及独立评估。最新结果见[百万采样验收报告](../../docs/build-reports/2026-11-04-RM65B百万采样验收与地图离线评估.md)：971,969 个有效样本，6,000 个独立可达目标召回为普通图 15.90% / RM4D 99.03%；RM4D 仍需精查，空格仍须保留求解回退。无需重跑已有百万采样，可进入离线候选查询验证。

建图与离线查询不需要 ROS 节点、实机驱动或设备连接；后文 MoveIt 仿真实验需要 ROS。模型核对及 RM4D 检查表见[初始报告](../../docs/build-reports/2026-11-04-RM65B离线可达性地图与RM4D适用性验证.md)。

2026-11-05 已新增[历史巡检点位的 MoveIt/地图规划执行对照](../../docs/build-reports/2026-11-05-RM65B巡检点位地图先验与MoveIt对照.md)及[WSL 直连操作清单](../../docs/guide/2026-11-30-RM65B-WSL直连与地图先验测试清单.md)。同一 KDL 后端上当前关节初值已很有效，故推荐先尝试当前初值，再按需使用地图；新增常驻只读服务 `scripts/reachability_prior_service.py` 提供 `/reachability/compute_ik`，不调用运动接口。历史点位对照不证明实机整轮提速，尚未切换部署工程。

## 模型与边界

- 官方模型：历史地图使用 `rm_65.urdf`，原始参考现存于 `/home/ww/realman_ws-archive/upstream/realman_ros2/rm_description/urdf/`；工作区中的标准模型路径为 `src/realman_rm65/rm_description/urdf/rm_65.urdf`。原始参考为 RealMan commit `c941b565e4f9174afa36561f143ef5fbbb744750`。用户已确认标准 Link6，无六维力传感器。这是历史地图的模型身份；当前巡检部署使用控制器校准模型。
- 地图表示 `base_link_T_Link6`，列向量，米、弧度、四元数 **xyzw**，关节顺序 `joint1…joint6`。Link6 原点不是质心；不加入夹爪 TCP、相机、安装座、地面或机身碰撞模型。
- 位置采样限位取 **URDF ∩ 部署 profile 的规划位置限位 ∩ 接口 contract**；当前有效正负限位为 `[3.1, 2.268, 2.355, 3.1, 2.233, 6.28] rad`。速度、加速度、scaling 不决定静态可达范围。
- FCL 对官方 STL 三角网格进行全部 15 对非相邻连杆碰撞检查；仅跳过 6 对相邻连杆。比现有 SRDF 的 `Never` 屏蔽更严格。保存完整碰撞位掩码，可按 manifest 的对照表检查每一对；不把三角网格替换成凸包。
- 普通图保存位置与完整 RPY 三维姿态的稀疏索引，原始姿态仍用四元数保存。RM4D 为 **需调整的近似粗筛**：首轴只有 355.23°，不满足完整一周的严格假设；末轴足够旋转一周且轴线穿过法兰原点、方向为法兰 Z。模型与限位均未放宽。

## 环境

现有 `.venv-reachability` 已准备好。重新建立时，在 Ubuntu 22.04 / Python 3.10 下：

```bash
cd /home/ww/realman_ws
python3 -m venv --system-site-packages .venv-reachability
.venv-reachability/bin/python -m pip install -r scripts/reachability/requirements.txt
.venv-reachability/bin/python -m pip install --no-deps -e /home/ww/rm4d
.venv-reachability/bin/python -m pip check
```

RM4D 本地源码 commit 为 `970aa03227685e755ac82949cb292db0d8524d29`。若换路径，先改配置的 `rm4d_repo` 并安装该路径；运行时会核对实际导入路径。SDK 对照检查另外需要现有 `g++`、`strace` 和官方 x86_64 算法库。

## 移动巡检地图构建记录

移动巡检使用的 RM4D 源码仓库为 `https://github.com/mrudorfer/rm4d.git`，构建时检出的 commit 为 `970aa03227685e755ac82949cb292db0d8524d29`。仓库链接、commit、采样参数和机器人模型输入记录在 `config/reachability_rm65_controller_1p5m.json`。重新构建 150 万次采样的地图时执行：

```bash
cd /home/ww/realman_ws
.venv-reachability/bin/python scripts/reachability/run.py \
  --config config/reachability_rm65_controller_1p5m.json \
  --out data/reachability/mobile-rm65-1p5m-20261120 sample
.venv-reachability/bin/python scripts/reachability/run.py \
  --config config/reachability_rm65_controller_1p5m.json \
  --out data/reachability/mobile-rm65-1p5m-20261120 verify --full
.venv-reachability/bin/python scripts/reachability/run.py \
  --config config/reachability_rm65_controller_1p5m.json \
  --out data/reachability/mobile-rm65-1p5m-20261120 index
```

采样数、seed、分块大小、位置/姿态分辨率及 RM4D cell 参数以配置文件为准。`data/reachability/` 中的样本分片、索引和统计文件是离线运行输出，不纳入 Git。提交配置、构建入口和本节仓库来源记录即可复建地图。

## 小图构建、查询和可视化

以下默认配置 `config/smoke.json` 是 2,000 个尝试样本，seed=6504，每块 500，5 cm 位置格、RPY 各 15°、RM4D theta 5°，每格最多 4 个关节空间分散的代表构型。**样本预算包括碰撞样本**，不会无限重采直至凑够无碰撞数量。两种地图共用同一批无碰撞样本。

```bash
cd /home/ww/realman_ws
.venv-reachability/bin/python scripts/reachability/run.py inspect
.venv-reachability/bin/python scripts/reachability/run.py sample
.venv-reachability/bin/python scripts/reachability/run.py verify --full
.venv-reachability/bin/python scripts/reachability/run.py index
.venv-reachability/bin/python scripts/reachability/run.py query --pose 0 0 0.8505 0 0 1 0 --refine
.venv-reachability/bin/python scripts/reachability/run.py visualize
.venv-reachability/bin/python scripts/reachability/run.py evaluate --tests 30 --trials 8
```

`index` 同时构建 `ordinary.npz` 与 `rm4d.npz`；`query` 同时返回两种地图的命中、近邻初值，`--refine` 对两者各执行最多 4 个地图初值 + 8 个相同随机初值的 IK。精查阈值为位置 1 mm、姿态 0.5°，同时检查有效关节限位和全部非相邻自碰撞。`evaluate` 使用独立 seed=91065；**不用建图样本作准确率测试**。

`grid_hit` 只是粗格占用；`unknown_no_cell` 不代表不可达。即使命中，当前目标仍需精查。`verified_endpoint` 表示这份裸臂模型下找到了合格终点，不表示带相机/夹爪/底盘的碰撞通过，也不表示路径可执行。IK 失败保留 `unknown_ik_budget_exhausted`。

## 用户离线扩大采样

**已有百万数据已通过验收，无需重复执行。以下保留为首次采样及扩大预算的入口，只采样，不自动进入下一阶段：**

```bash
cd /home/ww/realman_ws
bash scripts/reachability/sample_offline.sh
```

默认 `config/offline.json`：一百万次尝试、每块 5,000、其余地图参数相同；输出 `data/reachability/offline-rm65b-standard/`。这是起步预算，不代表地图会收敛。若要自定配置、输出路径及总样本数：

```bash
bash scripts/reachability/sample_offline.sh \
  scripts/reachability/config/offline.json \
  data/reachability/offline-rm65b-standard 1000000
```

总样本数须为块大小的正整数倍；第三个参数是总预算，不是增量。保持配置和代码不变，同命令可续跑，也可改成更大的总预算。每块以 `SeedSequence([seed, chunk_id])` 独立生成，续跑不会改写已完成块。改变块大小会改变样本序列，须换输出目录。

需关闭终端时可由你自行后台启动，WSL 系统仍需运行：

```bash
mkdir -p log/reachability
nohup bash scripts/reachability/sample_offline.sh \
  > log/reachability/sampling.log 2>&1 < /dev/null &
echo $! > log/reachability/sampling.pid
```

查看 `status.json` 或 `progress.jsonl`，其中包含完成数量、碰撞通过数、每块耗时、吞吐和预计剩余时间。Ctrl-C / SIGTERM 会保存当前小块后退出；断电或 SIGKILL 最多损失正在写的一个块，重新运行将从最后完整块继续。`.lock` 防止同一目录双写；不需要持续保持助手会话。

完成标记是 `status.json` 的 `stage: sampling_complete`。**届时把输出目录告诉助手，由助手先检验再建图、评估。** 后续独立命令为：

本次后续步骤已执行完成，因此该目录当前 stage 为 `index_complete`。普通图、RM4D、`evaluation.json`、`dataset_audit.json`、`map.png` 和 `coverage.png` 均已生成；数据目录保持为 `data/reachability/offline-rm65b-standard/`。

```bash
.venv-reachability/bin/python scripts/reachability/run.py \
  --config scripts/reachability/config/offline.json \
  --out data/reachability/offline-rm65b-standard verify --full
.venv-reachability/bin/python scripts/reachability/run.py \
  --config scripts/reachability/config/offline.json \
  --out data/reachability/offline-rm65b-standard index
.venv-reachability/bin/python scripts/reachability/run.py \
  --config scripts/reachability/config/offline.json \
  --out data/reachability/offline-rm65b-standard evaluate --tests 300 --trials 24
.venv-reachability/bin/python scripts/reachability/run.py \
  --config scripts/reachability/config/offline.json \
  --out data/reachability/offline-rm65b-standard visualize
```

百万图查询（基座到法兰，不发送控制命令）：

```bash
.venv-reachability/bin/python scripts/reachability/run.py \
  --config scripts/reachability/config/offline.json \
  --out data/reachability/offline-rm65b-standard \
  query --pose 0 0 0.8505 0 0 1 0 --refine --trials 24
```

新增覆盖及索引追溯审计：

```bash
.venv-reachability/bin/python scripts/analyze_reachability_dataset.py \
  --config scripts/reachability/config/offline.json \
  --out data/reachability/offline-rm65b-standard --heldout 6000
```

这会同时重写固定 seed 的 `dataset_audit.json` / `coverage.png`，并单独导出
`rm4d_heldout_misses.json`。漏例保留独立 FK 真值关节、base→Link6 的 xyzw 位姿、降维键、
`z` 轴/方位角/`theta`/canonical XY 及周围一格占用数；漏例表示该精确键未占用，不表示不可达。
`ordinary` 的 exact hit 是同一独立目标的 xyz 5 cm 格 + RPY `(24,12,24)` 周期/俯仰格键存在，
仍然不表示邻格近邻、完整姿态容差命中或 IK 成功。

检查已安装瑞尔曼算法 SDK 的离线多解 IK（只使用算法 API，不创建设备句柄或连接设备）：

```bash
.venv-reachability/bin/python scripts/validate_reachability_sdk_all.py
```

该探针用标准 RM65 模型、身份 work/tool frame、弧度输入转 SDK 度数，逐支按 URDF FK 回代，
并报告有效限位及自碰撞筛选。SDK 返回的解仍需项目自身验证；SDK 默认位置限位不取代当前 URDF、
规划与接口限位交集。

固定预算比较新 FK 目标上的不同 IK 初值策略：

```bash
.venv-reachability/bin/python scripts/benchmark_reachability_seeds.py --targets 30
```

目标由独立随机流生成，见证 q 只写入 CSV 供评分，不作为任何求解初值。随机多初值与地图初值策略
各最多 24 个起点；地图策略以最多 4 个代表初值替换随机起点。CSV 分列记录地图查询、IK、总耗时、
调用次数、位置/SO(3) 残差和碰撞通过结果。该实验验证的是固定基座裸臂终点，不包含 MoveIt 路径。

小型 OMPL 路径检查要求 ROS/Gazebo 仿真先运行。脚本用离线数值 IK 生成通过限位/自碰撞筛查的关节目标，
从 3 个显式起点向最多 2 个目标分支发送 `/move_action` 的 `plan_only` 请求，不调用执行 action：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch manipulation_bringup realman_moveit_gz.launch.py \
  headless:=true use_rviz:=false with_gripper:=false wrist_camera:=false
# 另一个终端
source /opt/ros/humble/setup.bash
source install/setup.bash
.venv-reachability/bin/python scripts/test_reachability_paths.py
```

逐次路径结果写入 `data/reachability/offline-rm65b-standard/path-benchmark.json`。该检查不含真实工具、相机、底盘和巡检场景几何。

## 文件与版本

| 文件 | 内容 |
| --- | --- |
| `manifest.json` | 模型、网格、限位、接口、代码、RM4D 源码 SHA256；版本、坐标、单位、参数、环境及总指纹 |
| `samples-000000.npz` 等 | 全部原始 `q[N,6]`、`pose[N,7]`、`collision_mask[N]`、`within_limits[N]`，含碰撞和重算后越界样本 |
| `checksums.json` | 完整样本块校验和；块由临时文件原子提交 |
| `progress.jsonl` / `status.json` | 追加事件记录 / 最新状态，UTC 时间戳 |
| `ordinary.npz` / `rm4d.npz` | 稀疏格键、计数、原始样本行号代表；原始 q 与姿态不丢弃 |
| `index_stats.json` | 共享采样计算耗时、分别建索引耗时、存储大小、占用格数 |
| `evaluation.json` | 独立测试目标、真值依据、逐目标命中、每次 IK 残差/碰撞/限位及统计 |
| `verification.json` / `last_query.json` / `map.png` | 校验结果 / 最近查询 / 可视化 |

大数据与虚拟环境均在 `.gitignore`；本次摘要与结果图归档在报告的 `assets/reachability-20261104/`。样本原始字段为 float64，加载不启用 pickle。索引重建会读取全量样本并使用 Python 稀疏字典，百万级建议预留数 GB 内存；千万级需先测内存再调整实现。

## 安装座、机身姿态、相机外参复用

世界系相机目标记为 `world_T_camera`，候选基座姿态为 `world_T_base`，测得手眼外参为 `flange_T_camera`，则查询：

```text
base_T_flange = inverse(world_T_base) @ world_T_camera @ inverse(flange_T_camera)
```

安装座变动并入 `world_T_base`；相机变动只更新 `flange_T_camera`，均不重建裸臂地图。`query --pose ... --transforms transforms.json --refine` 可直接使用该公式；此时 `--pose` 是世界系相机目标，文件包含两个 xyzw 七元素数组 `world_T_base`、`flange_T_camera`，必须填真实外参。

底盘站位和 roll/pitch/yaw 可在外部枚举，然后逐个变换目标查询；上游 RM4D 的二维反向查询不能直接处理任意机身倾斜。此轮未开发底盘规划或全身控制。相机/安装座变化带来的碰撞几何、可见性、线缆与载荷约束须在查询后独立检查。

模型参数、碰撞网格或限位变化后，指纹不匹配将拒绝续采/查询旧地图。复制配置，指向新模型或限位文件，并用**新输出目录**重算：

```bash
.venv-reachability/bin/python scripts/reachability/run.py \
  --config scripts/reachability/config/modified.json \
  --out data/reachability/recomputed replay \
  --source data/reachability/offline-rm65b-standard
```

`modified.json` 需先按实际变更创建。`replay` 保留原始 q，重新计算法兰位姿、碰撞及限位标志，再执行 `verify --full`、`index`。收紧限位可过滤旧样本；放宽限位后的新增范围没有历史覆盖，必须另开采样数据集。重算数据集不允许直接追加均匀采样，以免混淆采样来源。当前适配器只接受原有六轴串联链和局部 Z 轴定义，结构改变会显式拒绝，需要重新核验。

## 已知限制与检查

普通 RPY 索引有周期接缝和万向节奇异性；精查使用 SO(3) 残差，种子近邻使用位置与四元数角距离。RM4D 省略基座方位和法兰自转，其有限关节范围及碰撞对称性无法提供严格等价；保留 `floor` 边界检查、`acos` 截断及极点处理，种子还原后依然精查。当前普通姿态格为 15°、RM4D theta 为 5°，不是相同角误差球，比较需连同分辨率解释。

FCL 结果只针对这份 STL、零 padding 和相邻屏蔽策略；未验证个体校准、控制器软限位、线缆、底盘、工具碰撞、重力/力矩及连续轨迹。冻结这些文件和环境可复现样本；耗时随机器及负载变化。

```bash
.venv-reachability/bin/python scripts/reachability/validate_model.py --save /tmp/rm65-model-validation.json
.venv-reachability/bin/python scripts/reachability/validate_sdk.py --save /tmp/rm65-sdk-validation.json
.venv-reachability/bin/python scripts/reachability/test_pipeline.py
```
