# RM65B 实机逐码拍摄与 MoveIt 手动执行

2026-11-13更新：[相机坐标核对与自动巡检验收](RM65B相机坐标核对与自动巡检验收.md)。夹爪默认绕Link6 Z旋转+90°；相机改用官方外壳原点与本机记录的内部TF。下文11月12日“外壳仍为示意”的描述是当时记录；当前轴向手眼适用性仍未核实。本指南仍为人工执行入口，不能当作实机全自动脚本。

适用于当前统一工作空间 `/home/ww/realman_ws`。流程由现场操作员执行 MoveIt 的 Plan/Execute；自动脚本只生成 RViz 查询目标和保存观测，不发 MoveJ、轨迹 action、Home 或停止命令。

## 接口和模型

- 机械臂当前状态：`/joint_states`、`/tf`；规划末端为校准模型的 `Link6`。该坐标代表控制器法兰/末端，不代表夹爪 TCP 已完成标定。
- MoveIt 规划组：`rm_group`，FollowJointTrajectory 控制器 action `/rm_group_controller/follow_joint_trajectory`，由 `rm_control` 连接官方 driver。
- OperatorPanel 显示当前 Link6 FK 和目标 Link6。预览输入为 `/manipulation/rm65b/set_goal_pose`（`PoseStamped`，base_link）及 `/manipulation/rm65b/set_goal_joints`（`JointState`，rad）。这两个输入只调用 MoveIt 的 `setQueryGoalState`；真正规划与执行由原生 MotionPlanning 面板按钮负责。
- 实机面板中的直发 MoveJ 仍映射到断开的 `/commissioning/blocked_movej_cmd`，本流程不用它。`allow_execution:=false` 时 MoveIt 只规划；只有显式 `true` 才启动 `rm_control` 并开放原生 Execute。
- ArUco `/commissioning/aruco/image` 提供框、ID、相机坐标轴和坐标文字；`/commissioning/aruco/observations` 是每帧观测JSON。RViz的 `ArUco boxes and axes` Image显示订阅前者。

## 启动

先在 Windows 确认 D455 已通过 usbipd attach 到 WSL。不要同时保留 `joint_demo.sh view` 的 camera/RSP/RViz；先在原终端 Ctrl+C 关闭那套显示，避免重复相机和 TF 发布者。若复用的现场栈已有 `/robot_state_publisher`，只有确认其正在发布同一控制器校准 URDF 后才设 `start_rsp:=false`；否则停止旧 RSP 并使用本 launch 的默认值。若 driver 由独立终端管理且已运行，可将 `start_driver:=false`；已有相机和深度着色器时将 `start_camera:=false`。

在 WSL 新终端：

```bash
cd /home/ww/realman_ws
source source_hardware_env.sh
export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1
ros2 launch robot_realman_moveit_config hardware.launch.py \
  start_driver:=true \
  driver_params:=/home/ww/realman_ws/config/rm65_site_feedback.yaml \
  start_camera:=true start_aruco:=true camera_rviz:=true \
  freeze_gripper:=true allow_execution:=true use_rviz:=true
```

若 driver 或 D455 已由另一终端运行，将对应 `start_driver` 或 `start_camera` 设为 `false`，避免重复连接；但 `start_camera:=false` 时需确保已有两个 `*_depth_colorizer` 节点。`start_aruco` 需有正在发布的 D455 RGB、CameraInfo 和对齐深度。确认图像窗口显示 RGB 与 ArUco 叠加图，机械臂模型随 `/joint_states` 更新；OperatorPanel 当前 Link6 FK 随反馈刷新。执行许可为开启状态，但本脚本不会替操作员点击 Execute。

## 本轮实机修正（2026-11-12）

硬件入口默认 `freeze_gripper:=true`：夹爪 CAD 按 q=0 固定，移除活动关节、mimic 和夹爪规划组，不等待夹爪编码器，也不发布伪造反馈。仅屏蔽这个固定附件内部的碰撞对；夹爪与机械臂、环境之间的碰撞体仍保留。该外形不是实际开口测量，不适用于夹爪开合任务。仿真入口与原 SRDF 不改，硬件入口在内存中构造固定模型。`freeze_gripper:=false` 恢复原活动夹爪模型和原 SRDF。

历史矩阵组合得到光学 Z 与 Link6 +Z 夹角约1.494°，横向距离0.11672m，轴向偏移0.06475m；前两者与现场“同向、横向约12cm”基本相符，但轴向距离和绕Z转角尚未现场确认。没有将矩阵取逆或把12cm写入Z。相机简化盒体长边原来误沿camera_link X前向，已改沿Y；RViz增加Link6与color optical两组坐标轴，光学Z为蓝轴。外壳原点/尺寸仍为示意，不代表镜头中心的精密CAD。历史手眼未变，因此也没有重算历史基座系标识码坐标。

重新启动时须让新RSP和MoveIt使用同一个固定夹爪模型，先停止旧显示入口；不要继续复用旧裸臂RSP。若独立驱动和相机仍运行，可将上方命令中的 `start_driver:=false start_camera:=false`，保留默认 `start_rsp:=true`。本轮临时测试的MoveIt和rm_control已退出，原驱动/相机保持运行。

已实机执行一次关节1减2°，MoveIt速度/加速度缩放各5%，13点轨迹约1.188s。静止后关节1到目标误差-0.03862°，其余关节目标误差最大约0.04599°。未自动返回，关节1停在约86.77962°。记录见 `records/moveit-hardware-probe-20261112/`。该结果验证命令行MoveIt→rm_control→driver→反馈，不代表RViz按钮、相机外参或整套巡检已验收。

本次巡检启动日志显示：Home 轨迹曾由 `rm_control` 接受并返回成功；后续请求在转发前被 MoveIt 拒绝，轨迹起点 `joint1=1.51461` 与实时报值 `1.55103` 相差约2.09°。只读8秒采样的1601帧中，六轴变化范围都小于0.009°，所以没有证据表明实机关节在振荡；RViz 规划起点/ghost 与实时姿态不一致更符合日志。OperatorPanel 已改为每次 Plan / Plan&Execute 前先用新鲜 `/joint_states` 更新 Query Start State，Execute 单独点击仍由 MoveIt 起点容差检查。

保存的 Home 图像里可见标记，但对应JSON没有同时间观测；本次独立ArUco汇总识别了ID 0、2、8、15，没有ID 14。旧固定地图视点状态为 `provisional_historical_hand_eye_unverified`，并非 `plan_best_pose` 选择结果，不能据旧视点图判断第13节算法的优先级表现。新脚本默认已改为请求候选，但尚未现场运行验证。

可复用的命令行探针（默认只规划）：

```bash
source /home/ww/realman_ws/source_hardware_env.sh
export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1
python3 /home/ww/realman_ws/tools/moveit_hardware_small_move.py \
  --offset-deg -2 --output /home/ww/realman_ws/records/moveit-small-$(date +%Y%m%d-%H%M%S)
# 现场明确需要执行时，在命令末尾增加 --execute；每次从当前姿态再减2°，不会自动往返。
```

## 人工逐点和记录

默认视点来源是现场 `align_node.plan_best_pose`，不是历史拟合的 marker 基座坐标。该服务使用当前图像的 ArUco PnP、当前 `base_link→camera_optical` 和 `Link6→camera_optical` TF，按第13节的字典序挑选候选。硬件流程运行时将服务参数 `plan_execute` 临时设为 false，校验后才调用；读取新生成的 `plan_<id>.json` 关节解并写入本次记录，随后只发布 RViz 查询关节目标。服务结束后恢复原参数。服务不可用、目标未检测或无候选时，该码跳过，不自动使用旧地图视点。

第13节的实际优先顺序应按代码理解为：先避免光轴偏离（aim 档最外层），然后在每个距离档里按倾斜从小到大找解；距离从偏好值开始，同级距离先近后远。找到第一个满足 `dq` 和限位余量约束的档就返回，档内再按评分选择方位/滚转/余量/关节变化。原始实现默认 `plan_execute=true` 时会通过厂商 MoveJ 自行执行，因此直接触发服务不适合本流程；脚本必须先将它切到候选模式并确认参数生效。

注意：该算法只能从**当前相机已经看见的码**求最优观察候选。离开当前视野的下一个码不会凭历史位置自动推算安全接近路径；需从可见码开始逐个处理，或由操作员用已验证的扫描点手动把码带入相机画面。历史基座点文件仍保留在 `src/inspection_pkg/config/site_markers_base_provisional.yaml`，但仅供显式 `--viewpoint-source provisional-map --accept-provisional-base-poses` 对照，不作为默认或已标定实机位姿。

```bash
mkdir -p /home/ww/realman_ws/records/site-inspection-$(date +%Y%m%d-%H%M%S)
OUT=$(ls -td /home/ww/realman_ws/records/site-inspection-* | head -1)/manual
source /home/ww/realman_ws/source_hardware_env.sh
export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1
ros2 run inspection_pkg site_inspection_walkthrough \
  --output "$OUT"
```

脚本顺序为保存的 Home 关节状态、ID 0/2/8/14/15、Home。Home 与 plan_best_pose 返回的关节候选都只更新 MoveIt 查询目标。每个目标必须在 RViz 用**当前实时关节**作为 Start State 后 Plan；检查路径从真实当前姿态出发，再由操作员点击 Execute。观察到位后回终端输入 `r` 保存，`s` 跳过，`q` 退出。输入 `r` 后，脚本等待更新 RGB，再按图像时间戳保存关节状态、base_link→Link6 TF、CameraInfo与观测JSON。候选记录保存在 `plan_best_pose_id_<id>.json`。任何点仍由操作员决定是否规划、执行或退出。

当前手动与自动巡检均只执行到位和信息记录，不判断照片质量或合规性。每次采集保存 `*_rgb.png`、从该RGB直接检测得到的 `*_aruco.png`、固定0.25–3 m TURBO映射的 `*_depth.png`；原始深度另存 `raw_depth/*.npy`，单位由JSON的 `depth_encoding` 定义。未检测到码仍保存标注图及空检测列表，不等待异步标注话题。缺少同步深度/TF等写入 `collection_issues`，不作为照片质量结论。独立后处理再判断图像用途；作业不自动运行质量评估。

历史原始深度补彩图及ArUco标注可用 `scripts/review_inspection_record.py`，必须输出到新目录，详见[19:06作业采集与多组点位报告](../build-reports/2026-11-14-RM65B多组点位比较与190613采集报告.md)。

```bash
ros2 topic echo /manipulation/rm65b/current_pose --once
ros2 topic echo /manipulation/rm65b/goal_pose --once
ros2 topic echo /commissioning/aruco/observations --once
```

记录位置由 `--output` 指定，脚本拒绝覆盖已有目录。基座目标文件为 `src/inspection_pkg/config/site_markers_base_provisional.yaml`；更换新测量数据后可通过 `--targets /绝对路径/new_targets.yaml` 指定。

## 边界

实机执行不是本轮自动验证结果。旧手眼外参的当前适用性、夹爪/相机支架与线缆的精确碰撞包络、现场桌墙和其他障碍尚未录入 MoveIt 场景；MoveIt 当前只能检查URDF/SRDF中的模型和已加载场景，不能据此推断整条路径无现场碰撞。脚本不加自定义距离/角度门限，但仍保留 MoveIt 模型关节限位、当前规划场景碰撞检查和操作者的逐段 Plan/Execute 决策。控制器 166.8 mm 末段参数已进入校准 URDF；相机显示几何和历史安装变换不等于现场碰撞包络/手眼已验收。

若规划失败或目标落在遮挡/场景外，脚本不会自动重试或换解后运动；可在RViz调整目标、重新Plan，或输入q停止流程。ArUco单平面姿态会有PnP分支歧义；当前检测显示用于观测，不单独覆盖基座目标表。
