# RM65B / D455 硬件操作

> 2026-11-12：已迁入统一工作空间；当前模型与隔离入口见[合并指南](统一工作空间与实机仿真隔离.md)。下文现场测量结论保留原实验日期。

**当前手动关节验收入口**：[ROS关节运动Demo与巡检地图先验验收](ROS关节运动Demo与巡检地图先验验收.md)。`tools/joint_demo.sh preview` 已完成只读预览（控制器 DH、ROS/TCP 反馈、FK 对齐和裸臂限位/碰撞检查）；`run` 仅供现场人员逐轴输入 `GO` 后执行，当前尚未代发运动。RViz 显示控制器末段长度校准模型及 RGB/彩色深度，执行记录写入 `records/joint-demo-*`。


**最新进展（2026-11-11，NAT relay复验）：Windows反馈转发到WSL已通，30秒6000包约200Hz，厂商SDK回调也通过。见[复验与ROS下一步](../../records/site-20261111/nat-relay-recheck/README.md)。下面初次检查的“WSL回程0包”为修复前记录；尚未验证完整ROS驱动发布与运动执行。**

最新实测（2026-11-11）：现场RM65-BI的TCP/SDK只读查询通过、UDP到Windows约200Hz，但WSL NAT回程0包；现场D455已USB3挂载，RGB/深度/IR/IMU有数据，ROS对齐帧率仍未通过。见[本次通信校核](../../records/site-20261111/README.md)及[状态、控制接口和可视化命令](../../records/site-20261111/interfaces-and-commands.md)。以下D435记录为历史；没有启动机械臂驱动或发布运动命令，测试相机节点已停止。

本说明从原独立硬件目录迁入主工作空间。已完成离线编译/动态库/消息导入检查。**2026-11-09 已连接 D435（109622071827）完成SDK枚举与短时采图诊断：识别通过，USB2下连续图像/对齐未通过**，详见[实测记录](../../records/d435-20261109/README.md)。测试相机节点已停止；机械臂驱动未启动，未改固件。保留原 `realman_ws/upstream` 与 `reaman-inspection`。现在已合并到 realman_ws；机械臂包统一在 src/realman_rm65，实机与仿真使用独立环境入口。

## 已准备的软件

| 位置 | 来源 / 状态 |
| --- | --- |
| `src/realman_rm65/{rm_driver,rm_control,rm_description,rm_ros_interfaces,rm_65_config}` | 从官方固定提交 `c941b565e4f9174afa36561f143ef5fbbb744750` 复制；标准 Link6 / RM_65 |
| `vendor/ros2_rm_robot_local.patch` | 部署补丁原文；仅把 rm_driver 部分应用到副本（六轴长度检查、电源/使能订阅等），未向 upstream 应用 |
| `src/inspection_pkg` | 部署仓库 `23af4005736be20574f3e7247e6365758d32ead9` 的任务包副本；编译通过，原启动工具仍有 `/root/ros2_ws` 路径，不能盲目运行 |
| `vendor/librealsense` → `sdk` | SDK v2.58.3，commit `dfd6aa91250f5c31521d72d627865417989bb4e7`，用户目录安装，FORCE_RSUSB_BACKEND=ON |
| `src/realsense-ros` | ROS wrapper 4.58.3，commit `60c850958d651130fc2cc3d10efb37ff5be93da5`，3 个包编译通过 |
| `vendor/ros-deps/opt/ros/humble` | 缺少的 diagnostic_updater 4.0.7，从官方 ROS deb 解包，未写 /opt/ros 或执行 apt install |
| `downloads/` | deb 留档；其中 4.58.4 / SDK 2.58.4 **未启用**，实际使用上表精确版本 |

基于现有 Ubuntu 22.04 / Humble 已安装依赖（libusb 开发包、CMake/Ninja、image_transport、cv_bridge、OpenCV ArUco、TF2、MoveIt 等）；本次不改系统包。RealSense Python bindings、viewer GUI 非 ROS 图像链所必需，未构建。SDK 使用用户态 RSUSB，不安装普通 Ubuntu 内核 DKMS 包来改 WSL 内核。

```bash
# 新终端：只加载本 workspace，不启动任何节点
source /home/ww/realman_ws/source_hardware_env.sh
bash /home/ww/realman_ws/tools/verify_offline.sh
# 原位重编译（已有锁定源码及解包依赖，无 sudo）：
bash /home/ww/realman_ws/tools/build_local.sh
```

离线检查只调用 SDK 版本函数 `rs2_get_api_version`，不创建 context/查询设备。检查记录在 `records/verify-offline.log`，来源/原始文件散列在 `records/asset-import.json`，相机版本/工具散列在 `records/versions.json`。三份 build 日志同目录。source 默认 ROS_DOMAIN_ID=42（若已有值则保留），实机阶段应显式统一所有终端并与仿真 86 隔离。

## D455：先 USB/IP，再单独启相机

提取依据：原部署 `tools/run/_start_camera_lowbw.sh`、交付 `raw/camera_params.yaml`。实际交付序列号 313522302736，记录固件 5.17.3.10；仅作为比对，不升级固件。巡检运行配置为彩色 1280×800@15、深度 640×480@15、对齐到彩色，IR1/IR2/IMU 关闭。原脚本中强杀进程、容器设备节点同步、电源设置不直接搬到 WSL。

D455 是 USB 设备，**机械臂网线或 mirrored 网络不能代替 USB/IP**。以下安装步骤为最初离线准备记录；2026-11-09 主机已有 usbipd 5.3.0，D435 已挂载，官方 udev 规则已由操作者安装。换设备/新主机时仍需核对下列步骤（会影响设备所有权）：

```powershell
# Windows 管理员 PowerShell 安装；本次未自动提权或执行
winget install --interactive --exact dorssel.usbipd-win
usbipd list
# 根据 list 找到实际 D455 busid，不要照抄占位符
usbipd bind --busid <BUSID>
# 普通 PowerShell 可 attach，保持 WSL 运行
usbipd attach --wsl --busid <BUSID>
```

接到 USB3 端口，先验证 usbipd/WSL 支持、线材与权限。RSUSB 走 libusb，避免同时启动 Windows RealSense 应用或第二个相机节点。需要时管理员在 WSL 安装源码附带的 udev 规则（本次无免密 sudo，未写系统路径）：

```bash
sudo install -m 644 /home/ww/realman_ws/vendor/librealsense/config/99-realsense-libusb.rules /etc/udev/rules.d/99-realsense-libusb.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
# 若权限仍未更新，detach/attach USB；不要用全设备 chmod 777 代替规则
```

接线后，由操作者在新终端**明确启动相机**（此脚本不启动机械臂）：

```bash
export ROS_DOMAIN_ID=42
bash /home/ww/realman_ws/tools/start_d455_manual.sh
# 另一个已 source 的同域终端：
ros2 param get /camera serial_no
ros2 param get /camera rgb_camera.color_profile
ros2 param get /camera depth_module.depth_profile
ros2 param get /camera align_depth.enable
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/aligned_depth_to_color/image_raw
ros2 topic echo /camera/color/camera_info --once
```

`config/d455_deployed.yaml` 显式锁定交付序列号（前导下划线由该版 wrapper 去掉）。换相机须核对序列号及重新评估标定。验收真实帧率、时间戳、深度有效率与 CameraInfo；最终 topic/frame 以运行输出核对。Link6→camera_link 手眼外参必须由唯一来源另行发布；不要将 optical 外参与 camera_link 外参混用，不能仅看到图像就宣称标定/巡检完整通过。USB/IP 的吞吐/抖动仍需长时间实测。

## 机械臂：编译就绪，不等于执行链验收

副本 `rm_driver/config/rm_65_config.yaml` 保留官方默认 `192.168.1.18/192.168.1.100`；部署记录为 `.124.18/.124.101`。**尚未替现场选择地址，不要直接启动默认 launch**。现场须核对示教器地址、ROS 6 轴 rad / SDK degree、基坐标/TCP/限位、UDP 推送目的地址；通过独立 params 文件显式传入已确认地址，启动后检查实际参数。driver 启动会建立 TCP 并配置 UDP 推送，不是只读探针。

已提供只生成配置、不连接设备的工具（地址须先在现场确认；输出文件不覆盖）：

```bash
cd /home/ww/realman_ws
python3 tools/make_rm65_params.py --arm-ip 192.168.124.18 --udp-ip 192.168.124.101 --output config/rm65_site.yaml
# 完成网络/反馈准备后才由操作者启动，非本次执行命令：
# ros2 run rm_driver rm_driver --ros-args --params-file config/rm65_site.yaml
```

需要的实机顺序：Windows 设备口与路由 → WSL TCP 只读状态 → 反向 UDP 频率/丢包/抖动 → rm_driver 反馈 → 模型/工具/场景 → MoveIt 只规划 → rm_control/CANFD 低速单段 → 到位/停止/断流验收 → 整轮巡检。初次验证不要运行自动回 Home/使能脚本。

详细操作与地图先验测试：[WSL直连与地图先验测试清单](RM65B-WSL直连与地图先验测试清单.md)。Windows mirrored 的网络配置、Hyper-V 防火墙仍未修改。SDK 与软件包准备解决了软件缺失，尚未验证机械臂 TCP/UDP、D455 USB 图像、真实工具几何、硬件停止/反馈及现地全程碰撞安全。

官方参考：

- https://learn.microsoft.com/en-us/windows/wsl/connect-usb
- https://github.com/realsenseai/librealsense/tree/v2.58.3
- https://github.com/realsenseai/realsense-ros/tree/4.58.3
