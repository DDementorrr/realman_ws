# RM65B 自动巡检与可选测试预览

2026-11-13 更新：正式巡检取消全流程前置预览、全路径五度扰动扫描和0.5°停点。MoveIt 负责带相机/夹爪模型的碰撞规划，限位附近保留5°余量。相机中心到标识平面保持至少0.35 m；视点间先退离当前平面，再在下一标识平面外侧进入候选视点。MoveJ 默认速度15%，单次到位等待至少90秒，并按运动幅度延长；不使用 CAN-FD。

## 正常巡检

退出旧硬件栈后，在终端一重新启动（选点节点有新参数，需要重启）：

```bash
cd /home/ww/realman_ws
bash scripts/start_hardware_stack_udp.sh
```

此脚本通过统一 bringup 启动 UDP 反馈、相机、ArUco 和选点节点，使用本机 ROS 域 43。它保持 `allow_execution:=false`，即不启用 MoveIt 通用轨迹执行。下方巡检程序另用 MoveJ 并等待现场确认。

终端二：

```bash
cd /home/ww/realman_ws
bash scripts/run_hardware_inspection_v2.sh
```

确认现场后输入 `EXECUTE`。程序依次选点、规划、运动、拍照、切换下一 ID，最后回到启动时的 Home；正常入口不生成概览图，不前置规划所有目标，不等待RViz逐段预览。`--execute` 可显式指定同一模式。

默认目标为 ID 0、2、8、15，可修改：

```bash
bash scripts/run_hardware_inspection_v2.sh --targets 0 2 8 15
```

本轮先在实际 Home 记录一张同步RGB/深度和关节/TF，识别全部目标，并保留本轮视觉快照。逐目标选点时复用这张图的目标几何，避免相机转向第一个目标后其余目标出画导致无法继续。这不是历史固定点表，不会读取上一轮坐标；环境或标识码移动后应开始新一轮。

每个目标：

1. 按相机到目标0.40–0.70 m、偏好0.55 m；不假设目标共面，再按倾斜/滚转降级顺序选择候选。去掉重复姿态，并利用实际URDF几何上界排除必然无解的IK请求。单目标搜索预算20秒；预算内未解出则记录并跳过，不发送旧目标。
2. 从**真实当前反馈**调用MoveIt规划，包含相机碰撞盒和夹爪碰撞网格；目标路径由 MoveIt 模型与场景碰撞约束决定，关节限位保留5°。目标切换时每个目标到点后返回 Home，再前往下一目标。不再做逐轴扰动扫描。
3. 将MoveIt关节路径的同向共线中间采样点合并，仅保留真实转折和终点。直线路径只发一条MoveJ；绕障路径保留转折，不能直接用起终点替代。角度保持原值，不做±2π绕回。MoveJ速度默认15%，每个必要转折读回到位。
4. 每段开始时发布该段 `/display_planned_path`，RViz 的真实机械臂状态随 `/joint_states` 更新；`/inspection/task/markers` 标出当前目标。规划动画不是实机运动反馈。
5. 到位后保存当前RGB、可匹配的深度、标注图、内参、关节和图像时刻TF。距离/居中/ID/深度一致性均作为拍摄质量记录，**不再因质量不合格退出**；拍照失败也记录并继续下一目标。运动拒绝、控制错误或反馈中断仍退出当前运动流程。

`summary.json` 中 `completed` 表示流程结束且照片无质量警告，`completed_with_warnings` 表示流程走完但存在未选出目标、照片偏差或拍照失败。`events.jsonl`、逐照片JSON保留具体原因；不能把“继续流程”当成照片验收通过。

## 仅测试时手动预览

```bash
bash scripts/run_hardware_inspection_v2.sh --preview
```

该模式只选择目标、规划全路线并保存一张 `route_preview.png`，不发布运动指令，不等待固定120秒。终端显示图像路径；图中是法兰路径与码心，完整附件姿态仍可看RViz。正常巡检不调用这个模式。

有需要时可额外手动把已存预览发布到RViz：

```bash
source source_hardware_env.sh
export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1
python3 scripts/show_hardware_inspection_preview.py records/本轮目录/preview.json --seconds 60
```

`--preview-seconds` 仅供预览模式结束前保持ROS进程存活，默认0，不是逐码检测等待时间。不要为了正常执行再先跑一次预览；测试需要时再调用。

## 当前速度与模型

15%对应J1/J2名义27°/s、J3–J6名义33.75°/s；实际加减速由控制器执行。可用 `--speed-percent` 覆盖，当前上限15%。

相机沿用历史旋转和XY，RGB光学中心在Link6中Z=+30 mm；相机底面+5 mm独立记录，不叠加到RGB位置。外参回代检查：

```bash
python3 scripts/correct_site_camera.py
```

MoveIt的模型碰撞规划只覆盖实际加载的模型与场景；未建立的支架、线缆或环境障碍不会自动出现。官方MoveJ使用控制器插补，其时间曲线不等于MoveIt的时间参数化。合并仅移除同一关节直线上的点，不移除绕障转折。本轮取消的是全路径五度扰动包络验证，保留限位附近5°规避，没有声明所有姿态周围±5°都无碰撞。

## 输出与离线验证

输出：`records/hardware-inspection-时间/`。

- `target_snapshot.json`、`001_home_start*`：本轮Home图像识别、图像时刻位姿。
- `plan_best_pose_id_ID.json`：候选、距离/倾斜、IK请求数及几何排除数。
- `route_progress.json`：逐段规划结果、MoveIt轨迹和合并后的MoveJ转折点。
- `events.jsonl`：实际发布、到位、拍照和跳过原因。
- `*_id_ID*.png/json`、`*_home_return*`：图像与同步反馈；`capture_quality` 含质量指标及警告。
- `summary.json`：流程与照片的最终状态。
- `preview.json`、`route_preview.png`：仅手动 `--preview` 生成。

```bash
source source_hardware_env.sh
python3 scripts/test_inspection_safety.py
python3 scripts/test_inspection_flow.py
```

本次改动的实测诊断和离线比较见 [精简流程记录](../../records/inspection-streamline-20261113/README.md)。
