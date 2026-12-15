# Livox MID-360 网络配置与实时采集

将已供电的 MID-360 和电脑的有线网口接到同一交换机的同一网络，雷达侧使用非 PoE 端口。以下 ROS 命令按本工作区实测的 Ubuntu 20.04 和 ROS 2 Foxy 编写。新电脑安装 Livox SDK2 和编译工作区的步骤见仓库根目录的说明。[Livox 快速入门指南](https://dl.djicdn.com/downloads/Livox/Mid-360/QSG/Livox_Mid-360_Quick_Start_Guide_multi.pdf#page=15) · [工作区编译说明](../../../README.md#编译)

## 本机实际修改

| 位置 | 修改 |
| --- | --- |
| Windows 有线网卡 `以太网` | 在已有 `10.0.0.3/24` 的接口上追加持久静态 IPv4 `192.168.1.5/24`。 |
| Windows Hyper-V 防火墙 | 添加持久入站规则 `WSL-Livox-MID360-192-168-1-105`，允许来自 `192.168.1.105` 的 UDP 流量进入 WSL 的本地端口 `56000`、`56101`、`56201`、`56301`、`56401`。 |
| 驱动配置 `MID360_config.json` | 将 `lidar_configs[0].ip` 从示例值 `192.168.1.12` 改为实测的雷达地址 `192.168.1.105`。 |

本机原先已启用 WSL 2 的 `mirrored` 模式，新增的 Windows 有线地址会同步到 WSL。`MID360.host_net_info` 的四个主机地址采用配置文件原有的 `192.168.1.5`。预览和录包测试在各自终端设置了 `ROS_LOCALHOST_ONLY=1`，把 ROS 2 节点间通信限定在同一台电脑。[驱动配置](../config/MID360_config.json) · [WSL 镜像网络](https://learn.microsoft.com/en-us/windows/wsl/networking#mirrored-mode-networking)

实测录包约 8.2 秒，收到 82 帧点云和 1,636 条 IMU 消息，分别约为 10 Hz 和 200 Hz。RViz 也订阅到了约 10 Hz 的实时点云。

## 1. 确定雷达和电脑的地址

MID-360 的出厂地址是 `192.168.1.1XX/24`，其中 `XX` 是序列号最后两位数字。例如末尾是 `05`，出厂地址就是 `192.168.1.105`。如果雷达改过地址，以 Livox Viewer 2 显示的设备 IP 为准。[Livox 快速入门指南](https://dl.djicdn.com/downloads/Livox/Mid-360/QSG/Livox_Mid-360_Quick_Start_Guide_multi.pdf#page=14) · [Livox Viewer 2 下载](https://www.livoxtech.com/mid-360/downloads)

下面以雷达 `192.168.1.105`、电脑 `192.168.1.5/24` 为例。换机器时，为电脑选一个与雷达同网段且未被占用的地址，并把下面命令和驱动 JSON 里的地址一并替换。这个有线地址用于同网段通信，网关留空。

## 2. 配置有线网卡

### Windows 11 + WSL 2

在 WSL 中用 `wslinfo --networking-mode` 检查模式。Windows 11 22H2 或更新版本可以在 Windows 用户目录的 `%USERPROFILE%\.wslconfig` 中设置镜像网络。如果文件已有 `[wsl2]` 段，把设置写在该段内。修改后保存正在运行的 WSL 工作，在 PowerShell 执行 `wsl --shutdown`，再打开 WSL。[Microsoft WSL 镜像网络文档](https://learn.microsoft.com/en-us/windows/wsl/networking#mirrored-mode-networking)

```ini
[wsl2]
networkingMode=mirrored
```

在**管理员 PowerShell** 查出接交换机的有线网卡编号并添加地址。网卡编号可能变化，本机配置时为 `21`，复查时为 `20`。给启用了 DHCP 的接口执行 `New-NetIPAddress` 会自动关闭该接口的 DHCP。如果还依赖原有线口的 DHCP 上网，可用一块单独的网卡接雷达。[New-NetIPAddress 文档](https://learn.microsoft.com/en-us/powershell/module/nettcpip/new-netipaddress)

```powershell
Get-NetAdapter -Physical | Format-Table ifIndex, Name, Status, LinkSpeed
$ifIndex = [uint32](Read-Host '接交换机的有线网卡 ifIndex')
$hostIp = '192.168.1.5'
$lidarIp = '192.168.1.105'

if (-not (Get-NetIPAddress -InterfaceIndex $ifIndex -IPAddress $hostIp -ErrorAction SilentlyContinue)) {
    New-NetIPAddress -InterfaceIndex $ifIndex -AddressFamily IPv4 -IPAddress $hostIp -PrefixLength 24
}
Get-NetIPAddress -InterfaceIndex $ifIndex -AddressFamily IPv4
```

在同一个管理员 PowerShell 添加 WSL 入站规则。以下端口分别用于设备发现、控制、状态推送、点云和 IMU。[Livox MID-360 UDP 协议](https://github.com/Livox-SDK/livox_wiki_en/blob/master/source/tutorials/new_product/mid360/livox_eth_protocol_mid360.md#port-description) · [Hyper-V 防火墙命令](https://learn.microsoft.com/en-us/powershell/module/netsecurity/new-netfirewallhypervrule)

```powershell
$ruleName = "WSL-Livox-MID360-$($lidarIp.Replace('.', '-'))"
if (-not (Get-NetFirewallHyperVRule -Name $ruleName -ErrorAction SilentlyContinue)) {
    New-NetFirewallHyperVRule -Name $ruleName -DisplayName "WSL Livox MID-360 UDP from $lidarIp" `
        -Direction Inbound -Action Allow -Protocol UDP `
        -VMCreatorId '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' `
        -RemoteAddresses $lidarIp -LocalPorts 56000,56101,56201,56301,56401
}
Get-NetFirewallHyperVRule -PolicyStore ActiveStore -Name $ruleName |
    Format-List Enabled, Direction, Action, Protocol, LocalPorts, RemoteAddresses
```

回到 WSL，确认有线网卡列出 `192.168.1.5/24`，并从该地址测试雷达连通性。

```bash
wslinfo --networking-mode
ip -br -4 addr
ping -c 2 -I 192.168.1.5 192.168.1.105
```

### 原生 Ubuntu

在 Linux 有线网卡上配置同一地址。先用 `ip -br link` 查网卡名，下面以 `enp2s0` 为例。用 `ip addr` 添加的是临时地址，重启后需重新添加。

```bash
lidar_iface=enp2s0
sudo ip link set dev "$lidar_iface" up
sudo ip addr add 192.168.1.5/24 dev "$lidar_iface"
ping -c 2 -I 192.168.1.5 192.168.1.105
```

如果由 NetworkManager 管理有线口，可用 `nmcli connection show --active` 查找对应的连接名，再用 `sudo nmcli connection modify "有线连接名" +ipv4.addresses 192.168.1.5/24` 保存到连接配置，用 `sudo nmcli device reapply "$lidar_iface"` 应用到当前连接。若 Linux 防火墙拦截入站，按上面的雷达来源 IP 和五个 UDP 端口放行。[NetworkManager 命令参考](https://networkmanager.pages.freedesktop.org/NetworkManager/NetworkManager/nmcli.html)

## 3. 配置驱动

在工作区的 `src/livox_ros_driver2/config/MID360_config.json` 填入实际地址。以下两种启动方式都读取此文件。[驱动配置文件](../config/MID360_config.json)

| JSON 字段 | 示例值 |
| --- | --- |
| `MID360.host_net_info.cmd_data_ip`、`push_msg_ip`、`point_data_ip`、`imu_data_ip` | 电脑有线 IP `192.168.1.5` |
| `lidar_configs[0].ip` | 雷达 IP `192.168.1.105` |

常规点云和 IMU 采集沿用文件里的端口，`log_data_ip` 留空。使用 `colcon build --symlink-install` 时，安装目录会直接引用源码配置。如果安装目录里是复制的文件，按原构建方式重新安装该包。启动日志中的 `Config file` 会显示驱动实际读取的路径。

## 4. 启动、预览和录包

在运行驱动、RViz 或录包的终端加载同一工作区。它们都在同一台电脑时，使用下面的本机 ROS 2 通信设置。若仓库克隆到了其他路径，先切换到实际根目录。

```bash
cd ~/project/unitree_go2
source /opt/ros/foxy/setup.bash
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1
```

每次选一种启动方式。两个启动文件都会启动雷达驱动并使用同一组 UDP 端口。

| 用途 | 命令 | `/livox/lidar` 消息类型 |
| --- | --- | --- |
| 使用 Livox 自定义点云 | `ros2 launch livox_ros_driver2 msg_MID360_launch.py` | `livox_ros_driver2/msg/CustomMsg` |
| 在 RViz 看实时原始点云 | `ros2 launch livox_ros_driver2 rviz_MID360_launch.py` | `sensor_msgs/msg/PointCloud2` |

预览启动文件会自动打开 RViz。手动配置时，在 `Global Options` 将 `Fixed Frame` 设为 `livox_frame`，添加 `PointCloud2` 显示并订阅 `/livox/lidar`。[仓库自带的 RViz 配置](../config/display_point_cloud_ROS2.rviz)

在另一个加载了相同环境的终端录制点云和 IMU。按 `Ctrl+C` 保存，再检查 bag 中的两个话题和消息数。

```bash
bag="mid360_$(date +%Y%m%d_%H%M%S)"
ros2 bag record -o "$bag" /livox/lidar /livox/imu
# 停止录制后在同一个终端执行
ros2 bag info "$bag"
```

## 常见故障

- **`bind failed`**。用 `ip -br -4 addr` 对照 JSON 的主机 IP，确认运行驱动的 Linux 能看到这个地址。再用 `ss -lunp` 检查是否已有另一份驱动占用了 Livox UDP 端口。
- **驱动启动后一直等雷达**。先检查供电、交换机两侧的链路状态和实际雷达 IP，再检查防火墙规则的来源 IP 与本地端口。WSL 中也要确认镜像网卡已获得目标地址。
- **RViz 空白**。确认话题类型为 `sensor_msgs/msg/PointCloud2`、话题为 `/livox/lidar`、固定坐标系为 `livox_frame`。同机各终端应使用相同的 `ROS_LOCALHOST_ONLY` 和 `ROS_DOMAIN_ID`。
