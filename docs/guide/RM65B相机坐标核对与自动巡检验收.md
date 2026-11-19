# RM65B 相机坐标核对与自动巡检验收（2026-11-13）

本轮只修改模型、离线检查和隔离仿真，不连接或运动实机。夹爪安装改为绕 **Link6 +Z 轴 +90°**；D455 外壳改用官方 CAD 原点；补齐本机记录的深度/左右 IR/RGB 坐标系。**没有重新标定 Link6→相机安装变换，也没有将未确认的轴向偏移清零。**

## 1. 64.8 mm 到底表示什么

原始文件是 `reaman-inspection/交付资料/raw/calibration.yaml`。清单把 `tf.parent/child` 和 `hand_eye.T_tool_cam` 放在同一摘要里，容易误以为二者是同一个矩阵；实际原程序 `calib_node.py:cb_save` 区分了它们：

- `hand_eye.T_tool_cam`：**T_Link6←camera_color_optical_frame**，将 RGB 光学坐标的点变到 Link6。
- `tf.matrix`：**T_Link6←camera_link**，在前一个结果上组合相机驱动内部 TF 后保存。
- `camera_link` 使用 RealSense 的机体轴：X 前、Y 左、Z 上，原点是左侧深度/IR1参考；不是 RGB 光心或外壳中心。
- `camera_color_optical_frame` 使用光学轴：X 右、Y 下、Z 前，原点是 RGB 光心。

采用列向量时：`p_Link6 = R_Link6_cam × p_cam + t_Link6_cam`。所以你贴出的 `T_tool_cam` 的平移列分别是 RGB 光心沿 **Link6 X/Y/Z** 的坐标：

|分量|保存值|含义|
|---|---:|---|
|X|−115.219 mm|沿 Link6 X；横向分量|
|Y|+18.674 mm|沿 Link6 Y；另一横向分量|
|Z|+64.755 mm|沿 Link6 +Z；轴向分量|

旋转矩阵不是单位阵不会改变平移列的表达坐标系。若改成逆矩阵，平移会变成 `−Rᵀt`，必须与旋转和父子坐标一起变换，不能只交换 Y/Z。这里是 **0.0648 m**，不是0.648 m。

RGB 光学 Z 与 Link6 +Z 约差1.494°；完整 RPY 为约 `[−0.792°, +1.267°, −93.407°]`。因此光轴接近平行，但绕光轴的方向不是“所有旋转都只有小角度”。不能把这个旋转整体置零。

本轮用原10组样本和原 Tsai 求解器离线回放，得到的矩阵与保存值差异为0。最大样本一致性残差为12.393 mm/2.114°；这是原样本上的一致性结果，**不是当前安装已验证，也不是精度保证**。仍没有独立证据解释当前实物的64.755 mm轴向距离；旧/新 Link6 参考、安装支架、深度零平面与法兰参考均需区别，不能宣称它来自124mm外壳的一半。

## 2. 外壳、RGB 与双目位置

此前模型把外壳中心错误地放在左深度原点，使124mm宽的外壳整体偏移约47.5mm。本次使用官方 `realsense2_description/urdf/_d455.urdf.xacro` 的 D455 外壳网格及原点偏置。增加 `d455_housing_center` 作为**名义外壳几何中心**，不把它当成标定光心。

本机相机内部几何取自 `records/commissioning-20261111/camera/stream_summary.json:static_transforms`，不照抄其他相机的工厂参数：

|参考点/坐标系|相对 camera_link 的位置（mm，机体轴）|
|---|---|
|左深度/IR1|`[0, 0, 0]`|
|RGB光心|`[−0.313, −59.183, +0.077]`，带实测微小旋转|
|右IR2|`[0, −94.986, 0]`|
|名义外壳几何中心|`[−8.35, −47.5, 0]`|

RGB在两IR之间，但不恰好处于两IR的中点。RGB光心、双目中点、外壳中心、底部螺丝安装点是不同参考点。按照原手眼推算，外壳中心在 Link6 系约为 `[−114.523, +30.523, +56.996] mm`，距 Link6 Z 轴约 **118.52 mm**；RGB光心距轴约116.72mm。这与“横向约120mm”接近，但不能单凭这一点证明全部安装参数正确。

用户提供的文章（lucky li，CC BY-SA 4.0）：<https://blog.csdn.net/weixin_41965898/article/details/137874318>。其59mm/95mm量级可用于结构交叉检查，具体外参以本设备为准。原文是ROS1命令，本工程用ROS2。

SDK 的 `depth_to_color` 描述 **深度点坐标→彩色点坐标**：`p_color=R_color_depth p_depth+t_color_depth`。TF中“父depth、子color”的位姿是它的逆；另有机体轴/光学轴转换。驱动源码 `realsense2_camera/src/tfs.cpp` 明确为 Extrinsics 和 TF 分别查询正反方向。SDK的9元素旋转数组为**列优先**，NumPy需 `reshape(3,3,order='F')`，不要直接按行重排。

本工程模拟RGB和配准深度都在 `camera_color_optical_frame`；**原始深度**才使用左侧 `camera_depth_optical_frame`。不能拿左右IR中点代替深度参考，也不能再次给配准深度叠加depth→color偏移。

实机已启动后，只读核对命令（先 `source source_hardware_env.sh`，不会发布运动）：

```bash
ros2 topic list -t | rg 'extrinsics|camera_info'
ros2 topic echo /camera/extrinsics/depth_to_color --once --qos-durability transient_local
ros2 run tf2_ros tf2_echo Link6 camera_link
ros2 run tf2_ros tf2_echo Link6 camera_color_optical_frame
ros2 run tf2_ros tf2_echo camera_depth_optical_frame camera_color_optical_frame
ros2 run tf2_ros tf2_echo Link6 d455_housing_center
```

IR流未启用时对应extrinsics话题可能不发布。无需为了此项检查开启IR流或改变已验证的深度配置。实机 `camera_internal_tf:=false`，内部TF由相机驱动负责；仿真从记录生成内部TF，避免双发布。

## 3. 更新模型与复查

```bash
cd /home/ww/realman_ws
source scripts/source_sim_env.sh
python3 scripts/sync_d455_device_frames.py --check
colcon build --packages-select robot_realman_moveit_config robot_gazebo manipulation_bringup --symlink-install
python3 scripts/verify_deployed_camera.py --report records/my-mount-audit/frames.json
```

`sync_d455_device_frames.py`（不带`--check`）可从原记录重新生成 `d455_device_frames.yaml`；记录与官方模型的哈希一起保存。该脚本不改安装手眼，也不连接相机。检查覆盖六轴几何/限位不变、夹爪+90°、本机SDK内部TF、Gazebo RGBD传感器与光学系一致、硬件无重复内部TF。它验证模型一致性，不验证实物安装。

新模型需要**重新启动**RSP、MoveIt和RViz，运行中的旧 `robot_description` 不会因磁盘文件变化自动更新。启动方式仍按[实机联合启动指南](RM65B实机逐码拍摄与MoveIt手动执行.md)。

## 4. 目前哪些自动流程能用

|入口|实际状态|
|---|---|
|`scripts/inspection_sim/run_demo.sh` / `run_inspection.py`|新自动巡检，四链路，**仅隔离仿真**，拒绝实机域和硬件节点|
|`src/inspection_pkg/.../site_inspection_walkthrough.py`|当前实机接口的人工Plan/Execute、逐点拍照记录；只发布预览目标，不自动运动|
|`reaman-inspection/ros2_ws/src/inspect_run.sh` + `tools/run/run_target.py`|历史实机全流程；依赖`/root/ros2_ws`、旧进程管理/速度/CANFD等，未完成当前接口下的全自动验收|
|`task_node`|源码明确标记legacy/废弃，固定点位状态机，不作为新视觉巡检入口|

因此，**已有自动仿真脚本和历史实机业务逻辑，尚没有已验收的“当前工作空间实机全自动四流程”入口**。不能仅删除simulation限制就运行：仿真MoveJ的100%代表适配器10°/s，不是实机速度；相机、时间基准、到位反馈和故障中止也需要实机适配。旧文件保留用于追溯。

## 5. 更新后的实机全自动验收顺序

以下是下一轮验收规范，**不是已完成的实机结果**；本轮未实现或启动新的实机自动执行器。

1. **几何与只读感知**：新RSP/MoveIt使用同一模型，核对Link6、RGB光轴、左右IR与外壳参考；先确认64.755mm轴向偏移是否适用。RGB/配准深度/CameraInfo/图像时刻TF与关节反馈一起记录。通过在线识别发现ID，不把历史固定码位姿表当任务输入。
2. **单目标只规划**：从实时观测重建目标位置/法线，按法线0.30m及字典序退化选点。显示当前ID、下一ID、相机候选和Link6目标；没有候选时明确unknown，不发布当前位置充当成功目标。
3. **自动单码**：独立实机执行适配器先完成一个目标的运动→关节/FK到位→新帧重新识别→拍照链路；保存动作前后关节、目标、实际残差、照片和失败原因。控制应答或RViz动画不能代替实机到位。这里的工作还未完成，不能用人工走通来宣称自动已通过。
4. **全自动多码**：沿用仿真状态顺序 Home→扫描发现目标→逐码选点→运动→视觉精修→拍照→下一码→Home。手动启动整轮后由状态机运行；明确区分运动故障中止与单目标无候选。保留现有MoveIt场景/限位/碰撞检查，不额外堆叠无依据门限。
5. **四流程对照**：MoveIt直接规划、地图初值+MoveIt、旧流程适配+数值IK+MoveJ、地图初值+同一IK+MoveJ。优先距离0.30m、退化序列、最终容差、搜索预算一致。每轮在相同起点重新观测同一组目标；报告候选数、地图查询数、外部IK次数、规划/执行/拍照耗时和实际成功数，MoveIt内部IK次数不可观测时记未暴露。先验图没有普遍提速保证。

MoveJ分支需保留其关节插值路径检查；它与MoveIt的路径不同，不能用终点合格替代整条运动检查。历史CANFD回程只可复用已验证的对应轨迹，不能因历史上回程成功而复用到新布局的新路径。

基座→Link6的150万样本地图可以继续用：夹爪旋转和相机外壳修正没有改变机械臂链。新的工具姿态转换、工具/环境碰撞与路径仍需按新模型重新验证；地图自身不提供这些保证。

仿真一键命令与四链路指标见[随机视觉巡检仿真指南](RM65B随机视觉巡检仿真验收.md)。本轮新模型复验目录：`records/inspection-mount-recheck-20261113/`；矩阵审计：`records/mount-frame-audit-20261113/frames.json`。旧模型下的成功次数不得冒充新模型或实机成功。

本轮四目标×四方法完成15/16次拍照；`map_moveit/ID3`在返回扫描姿态后未重新得到合格目标观测，候选/地图查询/IK计数均为0。脚本退出码2，整轮未全部通过；不能当作地图漏召回，也不能宣布新模型自动流程全通过。具体结果和原始失败保留在[复验记录](../../records/inspection-mount-recheck-20261113/README.md)。
