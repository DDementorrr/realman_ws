# Windows 主机 agent：RM65B / D455 接入清单

> 工作空间已于2026-11-12合并；当前目录与命令见[统一工作空间指南](2026-11-30-统一工作空间与实机仿真隔离.md)。以下现场状态按原记录日期理解。

日期：2026-11-05。本文是**待在 Windows 主机执行**的操作单；编写本文没有修改 Windows 地址、防火墙、WSL 模式或连接设备。旧报告中的网卡状态和 IP 是历史快照，必须重新检查。

可以让主机 agent 完成检查、准备配置和核验，也可以在具备相应权限时实施主机网络及 USB/IP 配置。管理员操作需要 Windows 提权；现场接线、核对示教器信息、关闭占用相机的应用及确认可中断 WSL 任务仍需操作者配合。本清单止于网络、USB 与软件环境就绪，**不授权启动机械臂驱动、使能、回 Home 或运动**。

## 两条接入链与运行位置

| 设备 | Windows 侧 | WSL 侧 | 需要说明 |
| --- | --- | --- | --- |
| RM65B | 设备网口 IPv4、直连路由、防火墙 | TCP 8080 请求、接收 UDP 8089 状态 | 优先验证 mirrored 网络共享；不需要 PCIe 网卡裸设备透传 |
| D455 | USB3、usbipd-win、bind/attach | libusb/RSUSB → ROS 相机驱动 | 这是 USB/IP，与机械臂网口独立；attach 后 Windows 应用不能同时占用相机 |

主机 agent 应运行在 **Windows 本地 PowerShell 环境**，例如 Windows Terminal 或未连接 Remote WSL 的 VS Code 终端。先检查 `$PSVersionTable`、`$env:OS` 和 `Get-Command wsl.exe`，确认没有仍在 Linux bash 中执行。ROS、SDK 和地图留在 WSL，不必再向 Windows 安装一套 ROS/RealSense SDK。

Windows 访问文件可使用 `\\wsl.localhost\<实际分发名>\home\ww\realman_ws\README.md`，先通过 `wsl -l -v` 确认分发名，不假定叫 Ubuntu。Linux `/home/ww` 不是 Windows 的 `C:\home\ww`。

## 可直接交给主机 agent 的任务

```text
请在 Windows 主机配置 RM65B 与 D455 的 WSL 接入，只做到主机网络/USB及软件环境验收，不启动机械臂驱动或任务。

先读取 WSL 中：
/home/ww/realman_ws/docs/guide/2026-11-30-RM65B-Windows主机Agent接入清单.md
/home/ww/realman_ws/docs/guide/2026-11-30-RM65B-WSL直连与地图先验测试清单.md
/home/ww/realman_ws/README.md

1. 先做只读盘点：Windows/WSL版本、实际分发名、设备网口、IPv4/路由、VPN/TUN、8089占用、Windows/Hyper-V防火墙和usbipd。保存状态与待修改差异。
2. 向操作者获取或核对实际控制器IP/掩码、主机专用网口及可用主机地址、D455 busid/序列号。历史 .124.18/.124.101 和序列号313522302736只作比对，禁止自行认定为当前值。
3. 在地址明确且无冲突后，可以备份并配置专用网口、合并mirrored设置、添加只针对机械臂IP/端口的防火墙规则，安装usbipd并挂接指定D455。不改Wi-Fi默认网关，不关闭整机防火墙，不桥接设备网与其他控制网，不整体关闭VPN/代理。
4. 需要管理员权限时明确指出具体命令和原因，使用正常UAC授权，不绕过提权。wsl --shutdown 会终止全部分发实例；先查运行任务，待操作者给出可重启时段后再执行，不杀采样/ROS/其他工作。
5. 完成Windows与WSL TCP只读状态、已有UDP推送被动接收、USB挂接和独立硬件软件检查。若控制器没配置UDP推送，只记录待现场配置，不启动driver代替只读测试。
6. 保留原始配置、日志、变更和逐项回滚命令；报告每项已通过/失败/待现场核对。零UDP包不直接判网络失败；TCP通不等于UDP通；USB挂接不等于相机图像验收。

禁止启动rm_driver/rm_control/start_stack/inspect_run，不调用任何MoveJ/CANFD/上电/使能/回Home/运动服务；不更新固件、不改真实几何/限位、不改原工程upstream或部署快照、不自动开机启动机器人。
```

只读盘点和上述有边界的主机配置可以连续完成；地址、设备身份、管理员权限或 WSL 重启时段缺失时，仅停在相应依赖步骤，继续其他独立检查。这里的主机接入授权不等于机械臂运动授权。

## 1. 保存主机现状（普通 PowerShell，部分防火墙查询可能需管理员）

```powershell
$RecordDir = Join-Path $env:USERPROFILE ('realman-host-records\' + (Get-Date -Format 'yyyyMMdd-HHmmss'))
New-Item -ItemType Directory -Path $RecordDir -Force | Out-Null
Start-Transcript -Path (Join-Path $RecordDir 'session.txt')
Get-Date
$PSVersionTable
Get-CimInstance Win32_OperatingSystem | Select-Object Caption,Version,BuildNumber
wsl --version
wsl --status
wsl --list --verbose
Get-NetAdapter | Format-Table Name,InterfaceDescription,ifIndex,Status,LinkSpeed
Get-NetIPAddress -AddressFamily IPv4 | Format-Table InterfaceAlias,InterfaceIndex,IPAddress,PrefixLength,AddressState
Get-NetIPInterface -AddressFamily IPv4 | Format-Table InterfaceAlias,Dhcp,InterfaceMetric,ConnectionState
Get-NetRoute -AddressFamily IPv4 | Sort-Object DestinationPrefix,RouteMetric
Get-NetConnectionProfile
Get-NetUDPEndpoint -LocalPort 8089 -ErrorAction SilentlyContinue
Get-Command usbipd,winget -ErrorAction SilentlyContinue
Get-Service usbipd -ErrorAction SilentlyContinue
Get-Command Get-NetFirewallHyperVVMSetting,New-NetFirewallHyperVRule -ErrorAction SilentlyContinue
Get-NetFirewallProfile | Select-Object Name,Enabled,DefaultInboundAction,DefaultOutboundAction
if (Test-Path "$env:USERPROFILE\.wslconfig") { Get-Content "$env:USERPROFILE\.wslconfig" }
```

agent 应另外保存**选定设备口**的 `Get-NetIPConfiguration`、IPv4 地址、DHCP/DNS、接口 metric 和路由，以及将修改的已有防火墙规则；涉及企业 VPN/代理时报告其是否覆盖设备网段，不输出凭据。没有某个命令应记录不支持，先核对版本，不直接更新所有软件或重置网络。

验收：明确分发名、专用物理设备口、当前网络模式、WSL 是否有工作任务、8089 的占用进程。若占用存在，用 `Get-Process -Id <OwningProcess>` 确认归属，不直接杀进程。

## 2. 接线与专用网口 IPv4（修改需要管理员）

- [ ] 操作者从示教器确认实际控制器 IP/掩码，确认当前 TCP 端口；标准 Link6 型号与现场设备一致。
- [ ] 网线连接指定物理口，`Get-NetAdapter` 显示 Up；D455 接到 USB3 口。
- [ ] 选择同一设备子网内、确认未占用的主机地址。历史示例为臂 `192.168.124.18/24`、主机 `192.168.124.101/24`；ping 无回应不能单独证明地址未占用。
- [ ] 仅修改专用设备口。此口通常不设默认网关/DNS，保留 Wi-Fi 的上网路由；设备网段与 VPN/其他网口重叠时先解决路由冲突。

agent 可通过 Windows“网络连接 → 指定以太网 → IPv4”设置，或生成针对已确认 ifIndex 的 `New-NetIPAddress` / `Set-NetIPInterface` 差异命令。不能使用批量 Remove-NetIPAddress 清除全部网口。已有静态地址或 DHCP 配置须先记录，按实际状态处理，不盲目追加多个同网段地址。

设置实际值后再用：

```powershell
# 将下面实际值替换后执行，所有后续命令共用；不要带尖括号直接运行。
$ArmIP = '<已确认的控制器IPv4>'
$HostArmIP = '<已确认的主机设备口IPv4>'
$ArmIfIndex = <已确认的设备口ifIndex>
$Distro = '<wsl --list --verbose列出的分发名>'
Find-NetRoute -RemoteIPAddress $ArmIP
Test-NetConnection -ComputerName $ArmIP -Port 8080 -InformationLevel Detailed
```

验收：所选源地址/接口通向物理设备口，TCP 8080 成功。测试会发起 TCP 连接，但不发送运动指令。失败时区分 link、地址、路由、端口/控制器服务，不用 ping 结果代替 TCP。

## 3. WSL mirrored 网络与防火墙

- [ ] 先核对 Windows 11/WSL 的 mirrored 支持与实际网络模式。
- [ ] 备份 `%UserProfile%\.wslconfig`；合并原有 `[wsl2]`，不要重复节或覆盖内存/CPU/代理设置。

```ini
[wsl2]
networkingMode=mirrored
firewall=true
```

- [ ] 保存并结束 WSL 内的采样/ROS/其他任务，确定可重启窗口，再执行 `wsl --shutdown`，重新打开指定分发实例。该命令影响全部 WSL 实例，远程 WSL 会话也会中断；主机 agent 应保留 Windows 日志。
- [ ] 重新检查生效模式，不只检查文件文本。若可用，在 WSL 运行 `wslinfo --networking-mode`；结合路由与 TCP/UDP 实测。不能以 `ip addr` 必须出现某个 Windows IP 作为唯一判据。
- [ ] 检查 Windows 和 Hyper-V 两层入站规则；优先维持默认策略，只为实际臂地址的 UDP 8089 放行。

管理员 PowerShell 示例，执行前需完成上节变量赋值与已有规则检查：

```powershell
$HostRuleName = 'RM65-Host-UDP8089'
$HyperVRuleName = 'RM65-WSL-UDP8089'
$WslCreatorId = '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}'
Get-NetFirewallRule -Name $HostRuleName -ErrorAction SilentlyContinue
Get-NetFirewallHyperVVMSetting -PolicyStore ActiveStore -Name $WslCreatorId
Get-NetFirewallHyperVRule -Name $HyperVRuleName -ErrorAction SilentlyContinue
(Get-Command New-NetFirewallHyperVRule).Parameters.Keys
# 仅在规则不存在时新建；存在则检查有效范围，不重复添加。
New-NetFirewallRule -Name $HostRuleName -DisplayName 'RM65 UDP8089 from arm' -Direction Inbound -Action Allow -Protocol UDP -LocalPort 8089 -LocalAddress $HostArmIP -RemoteAddress $ArmIP -InterfaceAlias (Get-NetAdapter | Where-Object ifIndex -eq $ArmIfIndex).Name
# 核对本机支持 RemoteAddresses 参数；若不支持，先确认等效的最小范围方案。
New-NetFirewallHyperVRule -Name $HyperVRuleName -DisplayName 'RM65 WSL UDP8089 from arm' -Direction Inbound -VMCreatorId $WslCreatorId -Protocol UDP -LocalPorts 8089 -RemoteAddresses $ArmIP
```

不得把 Hyper-V DefaultInboundAction 整体改 Allow，也不关闭 Windows 防火墙。不为尚无需求的 DDS 全端口或公网转发放行。usbipd 自带服务/防火墙配置应检查其来源与作用范围，不能用关闭防火墙解决 USB 连接。

mirrored 不适用或 VPN 冲突未解时，保留诊断结果；可以回退原部署 Linux 做硬件端。NAT 的 `netsh interface portproxy` 只转 TCP，不能解决机械臂 UDP 主动回传。

## 4. D455 的 USB/IP（Windows 主机执行）

先关闭 Windows 相机/RealSense 应用；挂接会将该 USB 设备交给 WSL。

```powershell
# 安装需要管理员/UAC；已安装先检查版本，避免重复安装或擅自升级。
winget install --interactive --exact dorssel.usbipd-win
usbipd --version
usbipd list
usbipd --help
usbipd attach --help
```

- [ ] 按实际 D455 的 USB 信息确定 busid；不要将其他 USB 相机、键鼠或存储设备传入 WSL。
- [ ] 管理员执行一次 bind；WSL 实例保持运行后，普通 PowerShell attach。

```powershell
$D455BusId = '<usbipd list中已核对的D455 BUSID>'
# 管理员 PowerShell
usbipd bind --busid $D455BusId
# 普通 PowerShell，按本机版本帮助使用；不要附加旧版命令格式。
usbipd attach --wsl --busid $D455BusId
usbipd list
```

USB/IP 与 WSL2 的连接共享机制以本机 usbipd 版本为准；不要仅凭 attach 使用了某分发名就假定设备被独占隔离到该实例。拔插可能改变 busid，重启后可能需重新 attach。本阶段不配置自动挂接任务、不升级 D455 固件。

## 5. 主机 agent 可调用 WSL 完成的验收

普通 PowerShell，使用已确认 `$Distro`；以下只读，不启动机械臂节点：

```powershell
wsl -d $Distro -u ww -- bash -lc 'uname -r; ip -brief address; ip route'
wsl -d $Distro -u ww -- bash -lc 'command -v wslinfo >/dev/null && wslinfo --networking-mode'
wsl -d $Distro -u ww -- bash -lc 'bash /home/ww/realman_ws/tools/verify_offline.sh'
wsl -d $Distro -u ww -- bash -lc 'lsusb; lsusb -t'
wsl -d $Distro -u ww -- bash -lc 'ss -lunp'
wsl -d $Distro -u ww -- python3 /home/ww/realman_ws/scripts/check_rm65_connection.py tcp-state --arm-ip $ArmIP
```

静止状态下，将最后一条只读响应的关节、单位、报警与示教器比对。若控制器**已配置**向主机推 UDP，可被动测试 30 秒：

```powershell
wsl -d $Distro -u ww -- python3 /home/ww/realman_ws/scripts/check_rm65_connection.py listen-udp --arm-ip $ArmIP --bind 0.0.0.0 --port 8089 --seconds 30
```

验收：来源正确，JSON 完整，记录频率、p95/max 间隔。若推送周期确为 5 ms，应接近 200 Hz；这不是硬实时保证。脚本不能配置推送、没有序列号丢包判定，不能把测得频率直接叫精确丢包率。未配置推送时零包标“待配置”，不判 TCP 或 mirrored 无效。不要为获得 UDP 数据自动启动 driver：它会修改控制器 UDP 推送配置。

D455 `lsusb`/attach 成功只证明 USB 可见，进一步还要核对速率、libusb 权限和应用图像流。若遇权限问题，在 WSL 由具 sudo 权限的操作者按独立硬件 README 安装 SDK udev 规则并重新挂接；Windows 管理员权限不自动等于 Linux sudo 权限。不用 chmod 777 或 root 常驻相机绕过权限。

本轮主机准备不自动启动相机；后续操作者可按 `/home/ww/realman_ws/tools/start_d455_manual.sh` 单独验收图像，锁定真实序列号，确认 15 fps 配置、对齐深度、CameraInfo 和时间戳。相机启动也不应连带启动机械臂。

## 6. 记录结果并交回 WSL

主机 agent 应返回以下表格，每项附日志而不是只写“已配置”：

| 项目 | 必须返回的证据 |
| --- | --- |
| 主机/WSL | Windows/WSL 版本、实际分发名、实际网络模式、是否已重启生效 |
| 设备网口 | 接口名/ifIndex、link、控制器/主机 IP 及掩码、实际路由/源地址 |
| 机械臂 TCP | Windows TCP8080 结果、WSL 只读状态响应及示教器核对情况 |
| UDP | 控制器推送是否已配置、目标地址/周期、包数/频率/p95/max 间隔/JSON 错误 |
| D455 | usbipd 版本、设备/busid、bind/attach、WSL lsusb 与速率、权限是否可用；未验证的序列号明确标出 |
| 软件 | `verify_offline.sh` 输出；是否仍缺包/库；相机图像流若未启动则明确待验 |
| 变更 | `.wslconfig` 和设备口备份、规则名称/范围、新安装软件、待完成事项 |

结束日志使用 `Stop-Transcript`。可将脱敏后的记录复制到独立硬件目录 `records/host-<时间>/`，不要混入百万地图目录或改写归档部署工程。

主机链路通过后，下一节点是 WSL 的模型/工具/相机外参核对与只规划影子测试。机械臂 driver 反馈、使能、停止和实际动作属于后续单独阶段；本清单通过不能替代它们。

## 7. 回滚与参考

agent 应针对**本次实际变更**生成回滚单：

- 恢复专用网口原 DHCP/静态地址、DNS、metric；不修改其他接口。
- 恢复 `.wslconfig` 备份；若此前无文件，只移除本次新增项；同样在合适窗口重启 WSL。
- 删除本次新建的 `RM65-Host-UDP8089`、`RM65-WSL-UDP8089`；原有规则若修改则恢复，不能一并删除。
- `usbipd detach --busid <BUSID>` 释放相机；需要撤销共享时管理员 `usbipd unbind --busid <BUSID>`。不影响其他 USB 设备，不默认卸载已存在的 usbipd。

参考：[Microsoft WSL 网络](https://learn.microsoft.com/en-us/windows/wsl/networking)、[WSL 配置](https://learn.microsoft.com/en-us/windows/wsl/wsl-config)、[USB 接入](https://learn.microsoft.com/en-us/windows/wsl/connect-usb)、[usbipd-win](https://github.com/dorssel/usbipd-win)。本机命令参数以 `Get-Command … -Syntax` / `--help` 为准。

配套：[WSL 接入与分级测试清单](2026-11-30-RM65B-WSL直连与地图先验测试清单.md)、[独立硬件环境](2026-11-30-RM65B硬件操作.md)。
