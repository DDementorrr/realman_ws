# 随机视觉巡检仿真验收

2026-11-13模型更新及本轮复验见[相机坐标核对与自动巡检验收](RM65B相机坐标核对与自动巡检验收.md)。新模型夹爪绕Link6 Z旋转+90°，D455外壳使用官方原点，内部TF使用本机快照；旧模型结果保留但不替代新模型或实机验收。

本流程自动执行 Home → 摆头扫描 → 在线发现 ID → 返回该码可见扫描姿态 → 视点搜索 → 规划/运动 → 新图像再对准 → 拍摄 → 下一码 → Home。不需要补录实机，也不从固定码坐标表读取任务目标。历史记录只提供初始 Home 和墙面的大致位置。

## 目标和视点

场景生成器在基座系 `Y=-0.80 m` 的竖直墙面、`X∈[-0.30,0.30] m`、`Z∈[0.35,0.95] m` 的 **0.60×0.60 m** 区域内随机布置 4 或 5 张码。ID 从所给字典集合随机选择，黑色方块边长 50 mm，间距至少 100 mm。随机种子可更换。该区域没有通过 IK 预筛成必然可达；失败必须留下原因。

识别器只读取 Gazebo 实际渲染的 RGB、同帧配准深度、CameraInfo、图像时刻 TF 和关节反馈。RGB 识别 ID 和角点，深度反投影并拟合局部平面获得位置和法线，PnP 用作尺度交叉检查及码的上方向。`truth_scoring_only.json` 只由独立评分脚本读取。仿真渲染器的相机内参以实际 CameraInfo 为准；不得拿配置中的主点覆盖实际值。

最佳视点是 `p_camera = p_marker + 0.30 n`，`n` 为朝向观察相机的码面法线；光轴指向码心。它不是“沿当前观察射线前进到30cm”。共享几何函数位于 `src/inspection_pkg/inspection_pkg/viewpoints.py`，当前 `align_node` 也使用该法线构造方式。

候选档顺序为：

1. 光轴偏离：0°、2°、5°、10°、20°、30°，最外层，最后才放松。
2. 距离：0.30、0.25、0.35、0.20、0.40、0.45 m；保持 0.20 m 搜索下限，浮点计算不会误跳过 0.20。
3. 每个距离内：倾斜 0°、10°、20°、30°、45°、60°；每档遍历方位和滚转。
4. 第一可行档内按滚转偏离、限位余量、关节行程排序，不再搜索更差档。

降级倾角相对**码面法线**定义。所有模式使用相同几何候选、最终位置1mm/姿态0.5°验收、限位余量≥2%、单关节变化≤3rad及搜索预算。后两项是本仿真对照统一约束，不继承旧实机脚本中多阶段调整余量/Δq的完整策略。预算不足记 unknown，不记物理不可达。每次搜索默认45秒/1500个候选，视觉精修每次独立计数，整目标累计调用数另行保留；一次不可中断的 ROS 服务和路径复核可能产生超时开销，实际耗时写入记录，45秒不是硬实时保证。

## 四条对照链路

|模式|视点/逆解|拍摄位运动后端|
|---|---|---|
|`moveit_direct`|相同候选，MoveIt 完整位姿约束规划|ExecuteTrajectory → Gazebo 控制器|
|`map_moveit`|近似RM4D候选格+代表构型/近邻+相同KDL精修|MoveIt关节目标规划 → ExecuteTrajectory|
|`legacy_movej`|当前/零位多初值KDL；旧流程顺序和视点几何|仿真MoveJ适配器 → FollowJointTrajectory|
|`map_movej`|近似RM4D初值+KDL精修|同一仿真MoveJ适配器|

旧仓库 `inspect_run.sh`、`tools/run/run_target.py` 含 `/root/ros2_ws` 绝对路径、进程清理、相机重启和实机 CANFD，因此本入口复用其业务顺序及当前视觉选点几何，重新适配执行/记录层；**不是原脚本不加修改直接运行，也不代表重新验收历史现场耗时**。视觉闭环使用新RGB-D观测重新选点；未复用旧版在线关节探测雅可比微调。所有模式的 Home/扫描/返回可见姿态使用相同 MoveIt 过渡，只有拍摄位运动后端不同。MoveJ仿真100%对应适配器10°/s，并非现场100%速度建议。

RM4D仅提供初值，不硬删空单元。地图模式最多4个地图初值加当前/零位兜底；无图模式使用后两者。相同时间/候选预算下，地图有额外初值，实际IK调用数必须比较。MoveIt原生内部IK次数未暴露，CSV中的`ik_calls=0`只表示没有外部`/compute_ik`调用。`candidate_count`是显式构造候选数，`analytic_exclusions`是共有几何必要条件排除数，两者不可等同于IK次数。

MoveIt检查当前规划场景，另在关节插值步长≤0.04rad处通过`/check_state_validity`检查整条路径。MoveJ分支也检查关节直线插值；模型含机械臂/夹爪和由**观测**建立的墙面代理，不能把它称为实机完整环境碰撞保证。终点、执行回读、图像居中≤3px、距所选距离≤2cm分别验收；无候选不发拍摄位运动，不会把当前位置当候选。目标失败会以红色和失败原因记录，随后继续下一个独立目标，最终进程退出码2表示存在未完成目标。

## 运行

在工作区根目录，新仿真终端中构建一次：

```bash
cd /home/ww/realman_ws
source scripts/source_sim_env.sh
colcon build --packages-select inspection_pkg manipulation_bringup --symlink-install
python3 scripts/inspection_sim/test_viewpoints.py
```

一键创建随机场景、启动仿真、执行四模式并生成对照图，结束后关闭它启动的Gazebo：

```bash
bash scripts/inspection_sim/run_demo.sh records/inspection-demo-seed20261112 20261112 5
```

将种子换为20261113、数量换为4可以更换码布局；目标坐标不需要提供给任务程序。已有Gazebo/MoveIt时该脚本拒绝再起一套；分终端调试如下：

```bash
python3 scripts/inspection_sim/generate_scene.py --output records/my-random-wall --seed 20261113 --count 4 --ids 3 7 11 19 23
ros2 launch manipulation_bringup inspection_sim.launch.py world_file:=/home/ww/realman_ws/records/my-random-wall/scene.sdf
```

第二终端：

```bash
cd /home/ww/realman_ws
source scripts/source_sim_env.sh
.venv-reachability/bin/python scripts/inspection_sim/run_inspection.py --output records/my-inspection-run --budget 45
.venv-reachability/bin/python scripts/inspection_sim/analyze.py --run records/my-inspection-run --truth records/my-random-wall/truth_scoring_only.json
```

可视化终端（机器人运动由自动任务执行，不用再点击RViz Execute）：

```bash
cd /home/ww/realman_ws
source scripts/source_sim_env.sh
python3 scripts/inspection_sim/show_rviz.py
ros2 topic echo /inspection/task/state
```

`show_rviz.py`从运行中的MoveIt读取URDF、SRDF及IK参数后启动RViz，避免仅`rviz2 -d`时缺机器人模型参数。也可在仿真启动命令添加`use_rviz:=true`，该入口自动使用巡检RViz配置及正确模型参数。一键脚本可用第四参数指定ID池，例如`bash scripts/inspection_sim/run_demo.sh records/new-ids 20261113 4 '3 7 11 19 23'`。

`/inspection/task/markers` 显示当前ID、阶段、下一ID及选定相机箭头；青色待处理、橙色当前、绿色已拍摄、红色失败。`/inspection/task/annotated` 显示实时ArUco框选与距离。`/inspection/task/viewpoint` 是所选相机光学系完整位姿，而不是Link6。候选关节/Link6位姿在每码候选JSON中；原生MoveIt路径显示保持可用。

## 文件和来源

任务输出包含扫描/Home/逐码的原始及标注PNG、米制深度NPY、CameraInfo、图像/深度/关节时间戳、同帧TF、候选、运动记录、逐阶段JSONL、`comparison.csv`、`summary.json`。独立评分额外生成`acceptance.json`、`comparison_summary.json`、`comparison.png`与`photos_montage.png`。

地图使用 `data/reachability/rm65-controller-1p5m-20261111` 的150万样本。加载时核对迁移前后模型/网格/限位等内容哈希、原始分片校验和、索引指纹及当前MoveIt关节轴/原点。旧清单保留原路径，不改写历史指纹；路径迁移证明写入`map_provenance.json`。地图不含相机外参。

WSL/Ogre本机贴图出现纯黑方块，因此随机码采用相同字典的黑白单元几何渲染；仍由真实RGB-D传感器渲染和OpenCV解码，没有把ID或码位姿注入感知。仿真理想深度、不含实际畸变/遮光/USB时序，当前外参只是仿真内部一致模型，不能由本验收推导实机手眼已校准或现场一定成功。单种子小样本仅验自动流程，不能据此宣布RM4D普遍加速；更广性能验证应重复独立布局和模式顺序。
