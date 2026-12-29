# Unitree Go2 基于现有三维定位的二维自主导航移植指南

适用项目为 `/home/rex/project/unitree_go2`，基于提交 `4cfca7f` 的源码、当前工作区中的数据和 ROS 2 Foxy 环境编写。面向后续实施移植的开发者和代码智能体。

参考源工程 `/mnt/g/AAproject/navigation` 的[四足机器人二维自主导航技术报告与移植指南](/mnt/g/AAproject/navigation/NAVIGATION_PORTING_REPORT.md)，主要使用其第 4～8 节的坐标变换、点云投影、地图供给、Nav2 和 Go2 运动桥设计，并结合本项目的定位实现补充具体接口、配置、实施顺序和验收方法。

本文是实施方案。现状描述已通过源码、配置、PCD 文件头和部分录包数据核对。后文的新功能包、配置文件、命令和参数示例是建议实现的内容，尚需编译和运行验证。

## 1. 推荐的移植路线

本项目已经实现了 FAST-LIO 局部里程计、BTC 全局重定位、快速鲁棒 ICP 精配准以及基于先验地图的持续定位。建议在此基础上接入 Nav2，继续使用现有三维定位系统确定机器人在地图中的位置。

主要工作包括以下五项。

1. **导航位姿适配**。将 FAST-LIO 的连续局部三维位姿和 `/localization` 的全局三维位姿投影到水平导航坐标系，生成一致的二维里程计、速度和 TF。
2. **实时障碍物感知**。采用源工程 `cloud_to_scan` 的算法，从本项目已经去畸变的 `/cloud_registered_body` 生成二维 `/scan`，根据实际地面、雷达安装外参和机身姿态筛选障碍物。
3. **二维静态地图**。从现有 `map.pcd` 和建图序列生成与 BTC、ICP 定位坐标严格配准的二维占据图。
4. **自主规划与跟踪**。使用 Foxy 版本的 Nav2，沿用源工程的 NavFn 全局规划和 DWB 局部控制思路。定位由 `prior_map_localization` 提供，导航入口只启动 map_server 和导航相关节点。
5. **运动闭环**。先利用现有录包验证 TF、地图、扫描、规划和速度输出，再通过 Go2 Sport API 接入真机，并使运动执行受定位、观测、指令时效和控制权状态约束。

### 1.1 移植后的数据流

```text
                    MID360 / rosbag
               /livox/lidar + /livox/imu
                            │
                         FAST-LIO
            ┌───────────────┼─────────────────────┐
        /Odometry     /cloud_registered      /cloud_registered_body
            │                │                     │
            │                │            ┌────────┴───────┐
            │                │            │                │
            ├────────────────┼─────→ BTC + FRICP           │
            │                │            │ /initialpose   │
            ├────────────────┴─────→ prior_map_localization│
            │                         │ /localization      │
            ▼                         ▼                    ▼
          连续局部位姿 ────────→ 导航适配节点 ←────── 实时去畸变点云
                                  │                 │
                             /odom_nav、TF         /scan
                                  │                 │
  map.pcd → 离线生成二维图 → map_server → /map     │
                                  │                 │
                                  ▼                 ▼
                                  Nav2
           NavFn ← 全局 costmap       局部 costmap → DWB
               ↑                                      │
       NavigateToPose / RViz Goal                 /cmd_vel_nav
                                                      │
                               定位与障碍物健康检查、指令限幅、控制权管理
                                                      │
                             /cmd_vel_safe → Go2 Sport 运动桥
                                                      │
                                           /api/sport/request
                                                      │
                                          Go2 运动 → 新传感器观测
```

定位加载的是同一场地的三维先验地图和 BTC 数据库。Nav2 的静态图由该三维地图及其建图观测派生。定位失效时，导航目标和速度执行需要随状态暂停或取消。

### 1.2 源工程模块移植决策

| 源工程内容 | 本项目的接入方式 |
| --- | --- |
| `livox_ros_driver2`、`FAST_LIO` | 使用本仓库已有版本、MID360 配置、网络设置及时间同步逻辑。 |
| `bridge/src/odom3D_to_odom2D.cpp` | 参考其平面投影思路，按本项目三维局部与全局位姿重新实现二维适配。 |
| `beichuanbot_bringup/src/odom2tf.cpp` | 由导航适配节点直接广播新导航 TF，消息位姿与同时间戳 TF 保持一致。 |
| `bridge/src/lidar_tf_broadcaster.cpp`、`bridge/config/lidar_tf.yaml` | 参考安装关系的组织方式，使用本机重新核准的 IMU、雷达和 Go2 机体外参。 |
| `bridge/src/cloud_to_scan_node.cpp` | 移植高度筛选、平面投影、角度分桶和最近回波算法，按本机修正重力方向、点云坐标系和观测原点。 |
| `go2_nav2/config/nav2_params.yaml` | 以 Foxy 的默认参数为底稿，迁移 NavFn、DWB、代价地图和控制限制。 |
| `go2_nav2/map/room*.yaml`、`room*.pgm` | 仅参考地图文件格式。本项目使用当前先验地图生成的新栅格图。 |
| `beichuanbot_bringup/launch/bringup.launch.py` | 参考启动组织方式，已有定位完成后再启动 navigation-only。AMCL、slam_toolbox 在这条导航流程中关闭。 |
| `bridge/src/nav_to_go.cpp`、`unitree_api`、`unitree_go` | 真机阶段参考 Sport 请求编码、定时发送和反馈接口，使用与本机固件相容的 Unitree ROS 2 功能包。 |
| `go2_description` | 如需显示和自体点云过滤，另行核准本机模型及实际安装标定。 |

## 2. 当前项目的实际接口和数据

### 2.1 定位链路

现有重定位入口由仓库根目录的 `1-prior_relocalization.sh`～`5-play_relocalization.sh` 组织。其中第 2 个脚本启动 `fast_lio` 的 `mid360_localization.yaml`，第 3 个脚本使用 `relocalization_t1.yaml`，实际回放文件由第 5 个脚本指定为 `data/go2/t2.db3`。这些脚本统一使用 `scripts/relocalization_env.bash`，默认 `ROS_DOMAIN_ID=87`、`ROS_LOCALHOST_ONLY=1`。

| 当前接口 | 类型与坐标系 | 实际行为及导航用途 |
| --- | --- | --- |
| `/livox/lidar` | 现有录包为 `sensor_msgs/msg/PointCloud2`，`livox_frame` | MID360 原始点云，约 10 Hz。 |
| `/livox/imu` | `sensor_msgs/msg/Imu`，`livox_frame` | MID360 IMU，正常约 200 Hz。 |
| `/Odometry` | `nav_msgs/msg/Odometry`，`camera_init → body` | FAST-LIO 的连续局部三维估计，同时发布这条动态 TF。名义输出受 10 Hz 雷达帧及同步状态限制，消息中的 twist 当前未填充。 |
| `/cloud_registered_body` | `sensor_msgs/msg/PointCloud2`，`body` | 当帧去畸变、已转换到 FAST-LIO IMU 系的点云。BTC 使用它，导航也应优先选择它。 |
| `/cloud_registered` | `sensor_msgs/msg/PointCloud2`，`camera_init` | 当帧配准点云。`dense_publish_en=false` 时使用降采样后的点，持续定位用它和同时间戳的 `/Odometry`。 |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped`，`map` | BTC + FRICP 向持续定位交接的完整三维 IMU 位姿初值。 |
| `/localization` | `nav_msgs/msg/Odometry`，`map → body` | 经先验地图匹配校正的全局位姿，twist 直接复制自 `/Odometry`。20 ms 定时器可能反复发布同一个测量时标。 |
| `map → camera_init` | 动态 TF | `prior_map_localization_node` 持有的全局校正变换，与 `/localization` 使用同一条新里程计的测量时标。 |
| `/btc_relocalization_node/status` | `diagnostic_msgs/msg/DiagnosticArray` | 在线 BTC 初定位、验证、交接和待机状态。可据此辅助判断初定位是否完成。 |
| `/prior_map` | `sensor_msgs/msg/PointCloud2`，`map` | RViz 地图显示程序加载的三维 PCD，显示用 0.5 m 体素降采样，transient-local 发布。 |

`mid360_localization.yaml` 已经开启 `scan_publish_en` 与 `scan_bodyframe_pub_en`，同时关闭累积地图发布和 PCD 保存，适合导航期间持续运行。FAST-LIO 将 `/Odometry`、两个 registered cloud 的时间戳以及 `camera_init → body` TF 统一设为本帧的 `lidar_end_time`。这些里程计和点云发布者采用深度 20 的普通 ROS QoS，可直接与可靠订阅匹配。

源码依据：[FAST-LIO 定位配置](src/FAST_LIO/config/mid360_localization.yaml) · [FAST-LIO 发布函数](src/FAST_LIO/src/laserMapping.cpp) · [重定位启动配置](src/btc_desc/config/relocalization_t1.yaml) · [持续定位配置](src/prior_map_localization/config/localization.yaml) · [地图显示节点](src/prior_map_localization/src/prior_map_display.cpp)。

### 2.2 全局位姿的生成方法

现有 BTC 节点将匹配后的初值交给 `/initialpose`。`relocalization_t1.yaml` 中 `dry_run=false`，BTC 查询和 ICP 的目标频率分别为 10 Hz、1 Hz，匹配使用鲁棒点到面 ICP（`method=5`），并要求 3 次一致性验证。交接成功后状态进入 `STANDBY`，计算任务停止。

持续定位首先等待一个有效初值（含原始 `map` 坐标系和完整三维 `body` 位姿），根据初值时刻的局部里程计建立 `T_map_camera_init`，之后名义上每 2 s 尝试一次基于先验地图的粗、精两级 RICP 校正。当前精配准接受条件为 `fitness > 0.95` 且 `inlier_rmse < 0.25 m`。

沿用其已有的变换关系，`T_map_body = T_map_camera_init × T_camera_init_body`。`/localization` 将校正后的全局机体位姿交给导航适配，每次全局校正的影响体现在导航的地图到局部里程计变换中。

当前持续定位只在初始化时接收初始位姿。配准失败后会沿用最后一次地图校正，BTC 待机状态也只表示初定位交接完成。因此持续导航还需要补充定位时效和有效性判据，详见第 7 节。

源码依据：[在线 BTC 节点](src/btc_desc/app/btc_relocalization_node.cpp) · [重定位状态机](src/btc_desc/src/btc_relocalizer.cpp) · [持续定位节点 `initialize_map_odom`、`publish_localization`](src/prior_map_localization/src/localization_node.cpp) · [持续地图纠正](src/prior_map_localization/src/global_localization.cpp)。

### 2.3 可用的本地数据和环境

| 数据/环境 | 当前核对结果 |
| --- | --- |
| `src/FAST_LIO/PCD/map.pcd` | 存在，二进制 PCD，包含 3,652,174 点。这是两个定位模块实际配置的先验图。 |
| `data/go2/btc_db.bin` | 存在，约 50 MiB，当前在线重定位脚本使用此文件。 |
| `data/go2/t1.db3` | 约 76.4 s，739 帧雷达、14,213 条 IMU。已有记录表明中段存在传感器断流及定位发散。 |
| `data/go2/t2.db3` | 约 119.4 s，1,195 帧雷达、23,876 条 IMU，适合作为首选回放输入并核对数据链路。 |
| `data/go2/t3.db3`、`t4.db3` | 约 109.2 s、91.1 s，可用于其他序列验证。 |
| `/home/rex/data/go2/map.db3` | 当前机器存在建图原始录包，约 393.5 s，3,935 帧雷达。 |
| `/home/rex/data/go2/lio_map/` | 当前存在建图 `/Odometry` 录包，约 3,917 条。 |
| `/home/rex/data/go2/btc_input/map/` | 当前存在提取的雷达帧和 `pose.txt`（3,100 行），可用于地图生成的初步轨迹和观测参考。 |
| ROS 2 | 仓库 README 指定 Ubuntu 20.04 + Foxy，当前实际安装目录为 `/opt/ros/foxy`。 |
| Nav2、机器人运动 | 本工作区及当前 ROS overlay 尚无 Nav2、`unitree_api`、`unitree_go`、Go2 速度执行器或机体 URDF。 |

上述回放包中有雷达、IMU 的有效消息，`/tf`、`/initialpose` 等注册的话题没有有效记录。回放时由本项目节点重新生成位姿和 TF。建图原始数据和提取结果位于工作区外，制作二维图前需核对它们与 `map.pcd`、`btc_db.bin` 是否属于同一次建图及同一坐标基准。建议记录源 PCD、BTC DB、来源录包和配套标定的校验和。

### 2.4 首先解决的实际差异

| 差异 | 对导航的处理 |
| --- | --- |
| FAST-LIO 的 `body` 是 IMU 坐标系，雷达带俯仰角安装，`camera_init` 的 z 轴可能与重力不平行。 | 从真实标定和重力方向构建水平导航坐标系。 |
| `/Odometry` 的 twist 为默认值，`/localization` 的速度也因此没有实测信息。 | 先利用连续局部位姿推导速度，后续可接入 FAST-LIO 真实速度或 Go2 机体运动反馈。 |
| 当前 `mid360_localization.yaml` 使用 `preprocess.lidar_type: 4`（PointCloud2 输入），但本仓库 `msg_MID360_launch.py` 现在配置为 `xfer_format=1`（CustomMsg）。 | 实时导航应使用 `xfer_format=0` 的驱动入口或 `rviz_MID360_launch.py`，保证 `/livox/lidar` 类型与 LIO 相匹配。 |
| 源报告主要给出 Humble 导航配置，本机是 Foxy。 | 使用 Foxy 同版 launch、控制器、代价地图和行为树，见第 6 节。 |
| 本项目已有断流恢复方案文档，当前实现仍属于一次初定位和持续跟踪模式。 | 回放可先验证导航接口，运动执行前落实定位故障停机判据，并按已有方案完善持续恢复。 |

实时雷达网络配置沿用本仓库的设置（主机 `192.168.1.5`、雷达 `192.168.1.105`）。参见 [MID360 驱动配置](src/livox_ros_driver2/config/MID360_config.json) · [真机实时采集说明](src/livox_ros_driver2/docs/mid360-network-setup.md) · [FAST-LIO 断流修复方案](src/btc_desc/docs/FAST-LIO断流恢复与MID360逐点时标修复方案.md)。

## 3. 三维定位到二维导航的坐标适配

### 3.1 为何本机需要水平导航坐标系

FAST-LIO 的 `ImuProcess::IMU_init()` 将初始重力写入 `init_state.grav`，当前实现未根据重力旋转初始世界坐标系。`camera_init` 因而可能保留初始 IMU 的倾斜方向。先验地图由这套建图程序生成，也需要检查其重力方向。

本次读取各包最前面的 200 条 `/livox/imu` 消息，计算了平均加速度与传感器 +Z 轴的夹角。所有记录的消息 frame_id 均为 `livox_frame`。

| 数据 | 归一化前的平均加速度方向分量（约值） | 与 +Z 夹角 |
| --- | --- | ---: |
| `/home/rex/data/go2/map.db3` | (-0.377, -0.015, 0.923) | 22.24° |
| `data/go2/t1.db3` | (-0.398, -0.008, 0.915) | 23.52° |
| `data/go2/t2.db3` | (-0.394, -0.046, 0.915) | 23.44° |
| `data/go2/t3.db3` | (-0.388, -0.095, 0.914) | 23.63° |
| `data/go2/t4.db3` | (-0.392, -0.024, 0.917) | 23.19° |

这些数值来自约 1 s 的起始样本均值，仅用于初步判断轴向和倾斜程度。驱动给两个传感器话题填写同一个 `livox_frame` 标签，实际 LiDAR 和 IMU 原点的关系仍按标定处理，重力方向以 FAST-LIO 初始化状态和静止测量为准。由于初始俯仰明显，直接在原始 `map`、`camera_init` 中取 x、y、yaw 可能造成地图投影、障碍物高度和导航控制方向误差。单纯把 `camera_init` 改名为 `odom` 也会保留坐标轴倾斜。

因此本方案使用独立的重力对齐帧 `map_nav`、`odom_nav` 以及水平运动基准 `base_footprint`。原三维世界和局部坐标继续表达现有 PCD 和定位结果。

源码依据：[IMU 初始化](src/FAST_LIO/src/IMU_Processing.hpp) · [FAST-LIO 状态输出](src/FAST_LIO/src/laserMapping.cpp)。坐标约定参考 [REP-103](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0103.rst) · [REP-105](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0105.rst)。

### 3.2 推荐的 TF 树与发布者

```text
map_nav                                   导航使用的水平全局坐标系
├── map                                  固定的三维先验地图坐标系
│   └── camera_init                      三维局部世界坐标系
│       └── body                         FAST-LIO IMU 坐标系
│           ├── base_link                机体刚性控制中心（有标定时可发布）
│           └── livox_frame              雷达（需要 TF 时按实际外参发布）
└── odom_nav                             水平、连续的局部导航坐标系
    └── base_footprint                   Go2 控制中心的水平投影
        └── scan_nav                     虚拟水平扫描帧
```

| 变换 | 唯一发布者 | 时间及关系 |
| --- | --- | --- |
| `map_nav → map` | 导航适配节点/静态 TF 发布器 | 固定标定，所有同一场地的导航使用同一变换。 |
| `map → camera_init` | 现有 `prior_map_localization_node` | 已有动态 TF，全局校正。 |
| `camera_init → body` | 现有 `fastlio_mapping` | 已有动态 TF，连续局部运动。 |
| `body → base_link` | 已核准的标定；若需要可由适配节点发布 | 刚性安装外参，包含控制基准位置及机体朝向。 |
| `body → livox_frame` | 已核准的标定或 FAST-LIO 实际外参输出 | 如果继续在线估计，按对应测量时刻提供估计值。 |
| `map_nav → odom_nav` | 新的导航适配节点 | 从同一时标的全局和局部平面位姿求得，可随全局校正变化。 |
| `odom_nav → base_footprint` | 新的导航适配节点 | 用连续 `/Odometry` 得到，纯平面位姿。 |
| `base_footprint → scan_nav` | 新的导航适配节点 | 按当帧实际雷达原点的水平投影更新。 |

`base_link` 与 `base_footprint` 分属上述不同分支。每个 child frame 只有一个父帧，避免再广播 `body → base_footprint`、`odom_nav → body` 或导航到 `camera_init` 的第二条物理父边。在原定位已经建立的情况下，三维分支通过静态 `map_nav → map` 接入公共树。

导航分支将全局校正投影为 SE(2)，原定位分支仍然包含完整 SE(3) 校正。通过公共父级跨分支查询的姿态可能存在垂直和倾斜投影残差。第 4 节的实时点云适配直接利用局部三维状态计算传感器到水平面的变换，避免将全局纠正的残差传入局部避障。

### 3.3 标定参数及数学关系

统一记 `T_A_B` 为把 B 系中的点变换到 A 系的齐次变换，`p_A = T_A_B × p_B`。ROS 使用右手系，导航机体 x 向前、y 向左、z 向上。角度单位为 rad。

记 M 为 `map`，C 为 `camera_init`，I 为 `body`，L 为雷达 `livox_frame`，B 为 Go2 实际控制中心的刚性 `base_link`，N 为 `map_nav`，O 为 `odom_nav`，F 为 `base_footprint`。

需确定三个基本参数。

| 参数 | 含义 | 获取方法 |
| --- | --- | --- |
| `T_N_M` | 固定的三维先验图到水平全局地图变换 | 利用建图时的重力方向、场地地平面及指定导航地图原点离线标定。与二维图一同保存。 |
| `T_O_C` | 当前局部 LIO 世界到水平局部里程计的变换 | 每次会话从可信的 FAST-LIO 初始重力、起点和地面参考得到，局部健康期间保持常量。 |
| `T_I_B` | Go2 控制基准在 IMU 坐标系中的固定安装关系 | 实测本机雷达/IMU 安装位置、控制中心及机体前向，或使用已校准模型。 |

现有 FAST-LIO 配置中 `T_I_L` 的初始值为平移 `[-0.011, -0.02329, 0.04412]` m、旋转单位阵，它表示 **雷达 → IMU**，而 `extrinsic_est_en=true` 允许该值在线改变。源工程的机体安装参数和 IMU-LiDAR 参数属于两种外参。本机 `T_I_B` 尚缺实测标定，需结合真实安装求得，例如已知 `T_B_L` 时用 `T_I_B = T_I_L × inverse(T_B_L)`，固定机体外参应基于一致的、经核准的标定。

水平化可通过局部向上的单位向量构造。以 M 为例，取 `u_M = normalize(-gravity_M)`，将选定的地图水平 x 方向投影到垂直于 `u_M` 的平面，构造正交基。选择 x 参考向量 `e` 时需确保它与 `u_M` 不共线。

```text
x_M = normalize(e - dot(e, u_M) * u_M)
y_M = u_M × x_M
R_N_M = [ x_M^T ; y_M^T ; u_M^T ]
t_N_M = -R_N_M * p0_M
```

其中 `p0_M` 是选定的导航地图原点在 M 中的三维位置，建议选场地可验证的地面点，使 N 的地面参考高度有明确含义。对 C 可采用相同方法求 `T_O_C`，利用当前 LIO 会话的重力向量和局部地面基准。优先从 `state_point.grav` 提供带时标的只读重力信息，初期也可使用同会话的静止 IMU 数据推导，经 LIO 姿态和地面数据核验后冻结该变换。机器人运动中如需改变导航重力基准，应重新建立导航会话。

`T_O_C` 是导航适配节点内部的固定对齐关系，由局部重力和原点决定。TF 树中 `camera_init` 的父帧为 `map`，无需为 `T_O_C` 增加另一条 TF 边。

每个测量时刻 t 的局部和全局刚性机身位姿由以下关系获得。

```text
T_C_I(t) = /Odometry.pose(t)
T_M_I(t) = /localization.pose(t)

T_O_I(t) = T_O_C * T_C_I(t)
T_O_B(t) = T_O_I(t) * T_I_B
T_N_B(t) = T_N_M * T_M_I(t) * T_I_B
```

定义平面投影 `P(T)`，保留已经水平化的 x、y，取机身前向在水平面中的朝向。设 `R` 为 T 的旋转，`f = R × [1, 0, 0]^T`，则 `yaw = atan2(f_y, f_x)`。输出 z=0 和仅绕 z 轴旋转的四元数。若前向投影长度过小，视为姿态不可用。首版用于经确认的平面区域，局部高度参考与地图地面需相应标定。

```text
T_O_F(t) = P(T_O_B(t))
T_N_F(t) = P(T_N_B(t))
T_N_O(t) = T_N_F(t) * inverse(T_O_F(t))
```

`T_O_F` 决定局部导航里程计及速度，`T_N_O` 决定 Nav2 的全局位置修正。必须在同一时标下计算两个机体位姿。全局校正或重定位跳变时，`T_O_F` 仍由连续局部 LIO 决定。若位置修正较大，参照第 7 节处理导航任务和代价地图。

可以从现有三维校正额外计算 `T_N_O_full = T_N_M × T_M_C(t) × inverse(T_O_C)`。检查该变换旋转后的 O 系 z 轴与 N 系 z 轴夹角，并比较代表性障碍点经完整三维链与平面校正链投影后的位置差。全局 ICP 引入的明显俯仰或横滚校正会造成这种偏差。若误差已超过当前地图分辨率、场地测量容限或机器人安全余量，应重新检查重力标定及定位质量，再进入导航执行。

一个用于实现自检的 SE(2) 数值样例是局部位姿 (2 m, 1 m, 30°)，全局位姿 (10 m, 5 m, 90°)。对应 `T_N_O` 的平移约为 (9.8660 m, 2.7679 m)，偏航角为 60°。将它与局部位姿复合后应恢复原全局位姿。

### 3.4 `/odom_nav` 的消息与速度

| 字段 | 目标约定 |
| --- | --- |
| 话题和类型 | `/odom_nav`，`nav_msgs/msg/Odometry` |
| `header.frame_id` | `odom_nav` |
| `child_frame_id` | `base_footprint` |
| `header.stamp` | 同一条局部 `/Odometry` 的原测量时间 |
| `pose.pose` | `T_O_F`，应与同测量时间的 TF 一致 |
| `twist.twist` | 水平控制基准下的 `linear.x`、`linear.y`、`angular.z`，单位 m/s、rad/s |
| QoS | 首版采用 reliable、volatile、有限队列，以兼容 Foxy Nav2 里程计订阅。 |

当前 FAST-LIO 已在状态中计算 `state_point.vel`，但 `publish_odometry()` 尚未填充 twist，而且先 publish 再更新 pose covariance。持续定位原样复制输入的 twist。直接沿用它们会让 DWB 得到默认零速度。

最小实现可先使用连续、已完成外参补偿的二维局部位姿差分，并作适度低通滤波。

```text
dt = t_k - t_(k-1)
dx = x_k - x_(k-1)                 # odom_nav 坐标下
dy = y_k - y_(k-1)
dpsi = wrap(yaw_k - yaw_(k-1))
yaw_mid = yaw_(k-1) + 0.5 * dpsi

vx = ( cos(yaw_mid)*dx + sin(yaw_mid)*dy) / dt
vy = (-sin(yaw_mid)*dx + cos(yaw_mid)*dy) / dt
wz = dpsi / dt
```

以实际测量间隔计算 `dt`，对首帧、重复或倒退时标、超长间隔、过大位姿增量和 LIO 重置作失效处理并清除差分历史。初期可从 3～5 个连续有效点的短窗滤波开始，根据延迟和步态振动调整。速度未就绪时禁止执行运动。全局 `/localization` 的位置差分包含地图校正跳变，应只用于全局位置分析。

如果需要更高质量的反馈，可以在 FAST-LIO 现有 odometry 发布逻辑中补齐速度和正确的协方差，或发布单独的带时间戳状态。设 `v_I^C = state_point.vel` 为 C 系下 IMU 原点速度，`omega_I` 为同帧经偏置修正的角速度，`p_I_B` 为控制中心在 IMU 系中的杠杆臂，则控制中心在 O 中的速度为

```text
v_B^O = R_O_C * v_I^C + R_O_I * (omega_I × p_I_B)
[vx, vy] = Rz(-yaw_O_B) * [v_B^O.x, v_B^O.y]
```

偏航速率可由水平航向差分得到。机体明显倾斜时，IMU 自身的 z 轴角速度与水平航向变化存在差异。Nav2 可采用真实速度反馈，若补齐协方差，应在转换后按相应雅可比传播，并明确不可估计分量的不确定性。

### 3.5 建议的节点实现

建议在 `src/go2_navigation/src/nav_adapter.cpp` 中集中实现里程计、全局投影以及当帧点云适配，使用同一套标定与时标缓存。原 `cloud_to_scan` 的纯投影算法可在该包内独立实现，便于用固定输入进行验证。

- 订阅 `/Odometry`、`/localization` 和 `/cloud_registered_body`。若补充 FAST-LIO 状态输出，则读取与扫描时标一致的重力或雷达外参。
- 对连续 `/Odometry`，计算并发布 `/odom_nav`、`odom_nav → base_footprint`，保存有限数量的时标和局部三维变换。
- 对新的 `/localization` 测量时标，匹配同一局部位姿后发布 `map_nav → odom_nav`。当前发布端会重复旧消息，重复时标仅保留一次。可以复用已有的时标配对思路（`LocalizationNode::process_frame_if_ready`）。
- 对同一 LIO 帧的 `/cloud_registered_body`，使用该时刻的局部三维变换生成 `/scan` 及 `base_footprint → scan_nav`。
- `/map_nav → map` 的静态 TF 与地图文件共同加载，校准、局部时标匹配或状态失效时报告诊断原因。TF 时间戳来自测量时刻，接收时效另外使用单调时钟检查。

## 4. 障碍物感知适配

### 4.1 选择已有的当帧点云

优先订阅 `/cloud_registered_body`。`publish_frame_body()` 已经将去畸变的雷达点通过实际 `offset_R_L_I`、`offset_T_L_I` 转换成 IMU 系，因而输入是 `body` 坐标下的 XYZ 数据。该转换使用滤波器当帧的实际外参估计。

源工程的 `cloud_to_scan_node.cpp` 遇到 `body` frame 时将它直接改名为 `livox_frame`，属于安装外参近似。本项目应按输入实际 `frame_id=body` 和局部变换计算点坐标。`/prior_map`、`/Laser_map` 等累积或显示地图适合静态先验，动态障碍物使用实时当帧观测。

### 4.2 高度筛选与水平 LaserScan

F 是地面投影控制基准。令 S 为 `scan_nav`，使其 xy 原点对应实际雷达原点在水平面中的投影，朝向与 F 一致。扫描帧 z=0，所有合成扫描点表达二维平面位置。

先利用同帧局部状态把输入点 `p_I` 转入已经重力对齐的局部 O 系。

```text
p_O = T_O_I(t) * p_I
p_F = inverse(T_O_F(t)) * p_O

o_L_O = T_O_I(t) * T_I_L(t) * [0, 0, 0, 1]^T
o_L_F = inverse(T_O_F(t)) * o_L_O
T_F_S = translation(o_L_F.x, o_L_F.y, 0)   # yaw 与 F 一致
```

`T_F_S` 随本机步态、姿态及安装杆臂在水平方向的变化计算。如果需要精确的射线原点，应增加 FAST-LIO 同帧实际 `T_I_L` 的只读输出或使用经核实的固定外参。如果第一阶段暂用已有 YAML 的名义值，需记录与在线估计的误差并采用仅标记模式验证。

首先在 O 系或局部地面模型中计算点相对地面的高度（水平平地且 F 的 z=0 即可使用相应投影高度），进行地面、自体和过高回波过滤。对保留点以 S 为扫描原点做 XY 投影。复用源实现的核心算法即可。

```text
N = 720                         # 全周 0.5 度分辨率
angle_min = -pi
angle_increment = 2*pi/N
angle_max = angle_min + (N-1)*angle_increment
ranges[0:N] = +inf

for p_I in cloud:
    跳过非有限坐标、自体点和高度范围外的点
    p_S = inverse(T_F_S) * inverse(T_O_F) * T_O_I * p_I
    r = hypot(p_S.x, p_S.y)
    如果 r 在有效范围内:
        a = wrap_to_half_open_pi(atan2(p_S.y, p_S.x))
        i = floor((a - angle_min) / angle_increment)
        ranges[i] = min(ranges[i], r)
```

`+π` 和 `-π` 使用同一方向，处理浮点舍入导致的边界索引。以该点云原始测量时间作为扫描 header.stamp，`frame_id=scan_nav`，`time_increment=0`（所有点已统一到同一参考时刻），`scan_time` 依据实际周期，`ranges` 中的空角默认为无观测。发布采用 SensorDataQoS。

| 项目 | 源工程值 | 本项目首轮调试建议 |
| --- | --- | --- |
| 高度带（相对地面） | 0.30～0.60 m | 先在平坦路段用可配置高度带验证，例如 0.08～0.80 m，再根据地面起伏、最低应避障高度、腿摆和机体包络测定。 |
| 角度 | 360°，0.5° | 保留算法参数，实际覆盖由 MID360 当帧数据和遮挡决定。 |
| 投影距离 | 0.3～20 m | 调试可先沿用，注意当前 LIO 的 `blind=0.5` m 是原始预处理盲区，无法靠 scan 参数补回。 |
| 空角 | 原 YAML 填 21 m | 采用 `+inf` 并在 Nav2 配置 `inf_is_valid: false`，避免把无回波当作清除证明。 |
| 平面扫描原点 | `base_footprint` | `scan_nav` 在 XY 尽量与真实雷达位置一致。 |

高度带只是软件调试起点。低矮障碍物、阶梯、落差、扫掠腿部、头顶净空及遮挡需结合自体掩膜、地面可通行性和观测覆盖检查。测量参考高度随地形变化时应使用局部地面模型。二维导航首版范围限定在已确认的平坦通行区域。

### 4.3 代价地图清除策略

二维扫描中的最近障碍终点可直接用于标记障碍。射线清除还需要确定实际观测原点及经过的空间确实得到了观测。MID360 非重复扫描和三维点投影会产生许多空角，射线也可能在三维中从低矮障碍物上方经过。

1. 首次回放让 `marking=true`、`clearing=false`，检查墙面和障碍终点投影是否正确。此阶段动态障碍物标记可能积累，需要在试验之间重置代价地图。
2. 通过已知可移动障碍物、遮挡和盲区实验，验证从 `scan_nav` 发出的清除射线。只有具有足够自由空间证据的观测才用于清除，并保持 `inf_is_valid=false`。
3. 若实际场景需保留完整高度信息，可进一步提供清理后的实时 PointCloud2 给 ObstacleLayer/VoxelLayer。点云按真实时刻转换，显式提供相应传感器原点 frame，高度判定以局部地面为参考。

无有效原始观测、TF/时标匹配失败、严重遮挡或扫描停更时，导航适配报告感知无效。合法点云经高度过滤之后有可能一时没有障碍点，应结合原始有效点数量、区域覆盖和时间状态区分这种情况。

版本依据：[Foxy ObstacleLayer 观测参数](https://raw.githubusercontent.com/ros-navigation/navigation2/foxy-devel/nav2_costmap_2d/plugins/obstacle_layer.cpp) · [Foxy ObservationBuffer 原点和坐标变换](https://raw.githubusercontent.com/ros-navigation/navigation2/foxy-devel/nav2_costmap_2d/src/observation_buffer.cpp)。

## 5. 从已有 PCD 生成 Nav2 二维地图

当前 `src/FAST_LIO/PCD/map.pcd` 由持续定位和重定位共同使用，而 Nav2 的静态层需要 `nav_msgs/msg/OccupancyGrid`。建议为每张三维先验地图生成一套对应的二维图，在离线环节完成坐标水平化和可通行性处理。

### 5.1 推荐使用现有建图数据

当前 PCD 的原始 XYZ 包围盒约为 `[-155.52, -101.49, -58.83]` 到 `[94.44, 82.47, 59.38]` m。将第 3.1 节建图包的起始平均加速度作为初步向上方向进行旋转（尚未校准地面原点），得到的水平地图 XY 包围盒约为 `[-151.1, -101.3]` 到 `[101.7, 82.4]` m。若整体采用 0.05 m/格，将形成约 1,860 万个栅格。

在同一近似旋转下，已有 `btc_input/map/pose.txt` 的 z 约分布在 -1.65～0.70 m。场地不同位置可能存在实际高差及重力估计偏差，制作地图时应核查地面和路径全长。首版优先选取地图中已知可通行且有录包覆盖的一段区域，确认地面参考，按 0.05 m 或 0.10 m 分辨率生成局部静态地图，减少未知空间和全局代价地图开销。

建议使用以下数据。

- `src/FAST_LIO/PCD/map.pcd` 提供三维墙面、固定障碍物和路面几何。
- `/home/rex/data/go2/map.db3`、`/home/rex/data/go2/lio_map/lio_map_0.db3` 提供原始雷达/IMU 和对应里程计，可按需要生成带时标、真实观测原点的去畸变点云。
- `/home/rex/data/go2/btc_input/map/velodyne/` 与 `pose.txt` 可用于初步验证原三维轨迹和地图覆盖。提取程序使用雷达 header 时标与近邻 odom 配对，并将 IMU 位姿乘以 LiDAR→IMU 外参。原始帧存在运动畸变且默认使用 MID360 名义外参，精确射线生成时优先使用同帧去畸变结果与实际外参。

来源格式及接口参考 [ros2bag_extract 使用说明](src/ros2bag_extract/README.md) · [提取与配对实现](src/ros2bag_extract/ros2bag_extract/extract.py)。

### 5.2 地图生成算法

建议在 `go2_navigation` 中增加离线工具 `build_nav_map`，复用现有 PCD 读取、点云处理和录包提取能力。输入包括 PCD、已核准的 `T_N_M`、导航区域、分辨率、地面阈值、观测帧与对应轨迹（若可用）。输出地图、标定文件及地图生成参数。

1. 按 `p_N = T_N_M × p_M` 将原地图水平化，检查地面、墙体、轨迹和标志物的位置。选择一个固定的导航原点、方向、区域边界和地面参考。
2. 对数字地图目标区域做局部地面或平坦度估计，依据 Go2 的实际可通过高度、机身和步态包络筛选障碍、地面及不可通行区域。处理高度不足、地面突变和地图证据不足的网格。
3. 将确认的固定障碍投影到栅格并累积占据证据。对于原地图的稀疏区域，可以用建图时的多帧观测补充，确保低障碍和墙面连续性。
4. 利用已有观测原点、可信地面回波和切实观测过的通行空间产生自由空间证据。射线清除按三维真实观测和障碍高度处理。已有实际行走轨迹也可帮助界定已验证通行走廊。
5. 以占据、自由、未知三态初始化和更新栅格。地图上缺乏占据与自由证据的格子保留未知。有歧义的区域结合实际场地或其他地图信息进行人工核验。
6. 保存地图图像和 YAML，连同 `T_N_M`、区域和地面处理参数记录版本。后续如果重新跑 LIO 建图，应证明新扫描及轨迹与原始 PCD/定位 M 系配准，或者将它们先变换回现有 M 系。

若暂时只能读取最终 PCD，可以先生成占据候选图并根据可核实的路面和走廊标注自由区域，用于首轮规划调试。具备带位姿的原始观测后再提高自由空间和地图覆盖质量。这能避免把所有无点区域直接判为可通行。

对于在 `map_nav` 下轴对齐的栅格，定义原点 `(ox, oy)`、分辨率 `r`、宽高格数 `W,H`，网格索引和图像坐标为

```text
i = floor((x_N - ox) / r)
j = floor((y_N - oy) / r)
0 <= i < W, 0 <= j < H
OccupancyGrid index = j * W + i
PGM column = i, row = H - 1 - j
```

保留真实网格原点和尺寸。Nav2 Foxy 静态层以地图 x、y 原点和分辨率创建轴对齐 costmap，建议输出 origin 的 yaw=0，将所需旋转全部体现在预先固定的 `T_N_M` 中。[Foxy StaticLayer 源码](https://raw.githubusercontent.com/ros-navigation/navigation2/foxy-devel/nav2_costmap_2d/plugins/static_layer.cpp)

### 5.3 导航地图文件约定

建议将本机派生数据放入现有数据目录。

```text
data/go2/nav_map/
├── map_nav.pgm         # 三态占据图
├── map_nav.yaml        # Nav2 map_server 文件
└── alignment.yaml      # 固定 T_map_nav_map、数据来源、场地与生成参数
```

`alignment.yaml` 建议至少记录 `parent_frame: map_nav`、`child_frame: map`，以及 `T_map_nav_map` 的三维平移和归一化四元数 `[qx, qy, qz, qw]`。同时记录先验地图校验和、二维 YAML/PGM 的版本、实际范围、分辨率、地面和占据判据。离线生成工具和在线导航 launch 使用同一份标定，输入时校验 frame、旋转归一化、数据版本和地图参数。

地图 YAML 格式如下。`origin` 示例中的数值由实际生成区域确定。

```yaml
image: map_nav.pgm
mode: trinary
resolution: 0.05
origin: [0.0, 0.0, 0.0]  # 示例，实际填入 ox、oy、0
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

建议生成 8 位灰度 PGM，采用以下灰度编码。

| 网格状态 | OccupancyGrid 值 | PGM 灰度 |
| --- | ---: | ---: |
| 占据 | 100 | 0 |
| 自由 | 0 | 254 |
| 未知 | -1 | 128 |

这里需要特别注意源地图的未知灰度。据 Foxy 的 map_io，`negate=0` 时占据概率为 `1 - gray/255`。源图使用的 205 灰度约对应 0.196，搭配 0.25 的 `free_thresh` 会被读为自由区域。建议在本工具中采用 128（约 0.498），并以 map_server 实际读回的占据值检查结果。使用现成 map_saver 保存地图时也应做此三态回读验证。[Foxy 地图加载及保存实现](https://raw.githubusercontent.com/ros-navigation/navigation2/foxy-devel/nav2_map_server/src/map_io.cpp)

map_server 加载此地图后向 `/map` 发布 `nav_msgs/msg/OccupancyGrid`，设置其 `frame_id=map_nav`，QoS 为 reliable、transient-local，以便晚启动的全局 costmap 获得先验地图。这一 frame 与 `/initialpose` 原有的 `map` 坐标系由静态变换关联。

如果选择重新采集二维图，也可以在独立建图会话使用水平 `/scan`、`odom_nav → base_footprint` 和 slam_toolbox 生成地图，随后明确将该图配准、重采样到 `map_nav`。本项目已有 BTC 与三维地图，首选从现有数据派生栅格，避免另建一套难以对齐的导航世界坐标。

## 6. ROS 2 Foxy 下的 Nav2 接入

### 6.1 版本及依赖

继续使用工作区现有的 Foxy 环境作为首次移植基线。先检查本机软件源和实际包版本，补齐 `navigation2`、`nav2_bringup`。如果发行版软件源无法提供相应包，则在独立 overlay 中编译同版 Nav2（上游 `foxy-devel`），记录使用的提交和构建版本。

```bash
cd /home/rex/project/unitree_go2
source /opt/ros/foxy/setup.bash
apt-cache policy ros-foxy-navigation2 ros-foxy-nav2-bringup
# 软件包可获取时安装
sudo apt install ros-foxy-navigation2 ros-foxy-nav2-bringup

source install/setup.bash
ros2 pkg prefix --share nav2_bringup
ros2 launch nav2_bringup navigation_launch.py --show-args
```

以 `$(ros2 pkg prefix --share nav2_bringup)/params/nav2_params.yaml` 为基准构造项目参数文件，保留同版本必要的参数及行为树插件。原报告的 Humble 示例需按下表调整。

| 接入点 | 本项目 Foxy 基准 |
| --- | --- |
| navigation-only launch | `nav2_bringup/navigation_launch.py`，启动 `controller_server`、`planner_server`、`recoveries_server`、`bt_navigator`、`waypoint_follower` 及导航 lifecycle manager。 |
| 地图生命周期 | 独立 `map_server`，通过手动 lifecycle 转换或 `lifecycle_manager_map` 激活。 |
| 静态地图 QoS | Foxy 导航 launch 会重写 `map_subscribe_transient_local`，启动时显式传入 `map_subscribe_transient_local:=true`。 |
| 里程计 | `bt_navigator.odom_topic` 与 `controller_server.odom_topic` 均使用 `/odom_nav`。Foxy ControllerServer 通过 OdomSubscriber 读取该参数与速度。 |
| 控制器目标检查器 | Foxy 使用 `goal_checker_plugin`（单数）与对应的 ID 参数段。 |
| 行为恢复 | `recoveries_server`，插件使用如 `nav2_recoveries/Wait`。Foxy 的恢复服务器实际读取 `transform_tolerance`。 |
| 行为树文件 | `default_bt_xml_filename`，`navigation_launch.py` 会从 launch 参数重写。 |
| 观测距离 | Foxy 的 ObstacleLayer 观测源使用 `obstacle_range`、`raytrace_range`。`expected_update_rate` 在 Foxy 代码中按秒转换为超时间隔。 |
| 速度输出 | Foxy 的控制器和恢复行为发布 `geometry_msgs/msg/Twist` 到 `cmd_vel`。标准 Foxy 导航 launch 中没有 Humble 的 velocity_smoother。 |

版本依据：[Foxy navigation_launch.py](https://raw.githubusercontent.com/ros-navigation/navigation2/foxy-devel/nav2_bringup/bringup/launch/navigation_launch.py) · [默认参数](https://raw.githubusercontent.com/ros-navigation/navigation2/foxy-devel/nav2_bringup/bringup/params/nav2_params.yaml) · [控制器里程计订阅](https://raw.githubusercontent.com/ros-navigation/navigation2/foxy-devel/nav2_dwb_controller/nav_2d_utils/include/nav_2d_utils/odom_subscriber.hpp) · [恢复服务器](https://raw.githubusercontent.com/ros-navigation/navigation2/foxy-devel/nav2_recoveries/src/recovery_server.cpp)。

### 6.2 平面规划与代价地图配置

推荐保留源工程的 NavFn（Dijkstra）全局规划及 DWB 局部轨迹评价算法。全局 costmap 使用 `map_nav`，局部 costmap 使用连续的 `odom_nav`，共用 `base_footprint` 与一致的机器人碰撞模型。

| 参数类别 | 原项目 | 首轮建议 |
| --- | --- | --- |
| DWB 最大 vx、vy、wz | 0.3、0.3 m/s、0.8 rad/s | 回放和仿真示例取 0.20、0.10、0.40，实际由 Go2 gait 和运动控制验证决定。 |
| DWB 速度采样 | 20×15×20，理论上界 6,000 组 | WSL 初期可用 12×9×12，检查 CPU 与跟踪表现后调整。 |
| DWB 控制频率 | 20 Hz | 目标 20 Hz，测量同时运行 LIO、持续 ICP、Nav2 时实际是否稳定。 |
| 局部窗口与分辨率 | 3×3 m、0.05 m | 可从 4×4 m、0.05 m 开始，结合实际体积、反应延迟、速度和制动距离确定。 |
| 局部 costmap 层 | VoxelLayer + InflationLayer（源数据为 LaserScan） | 先用 ObstacleLayer + InflationLayer 验证二维投影。 |
| 全局 costmap 层 | StaticLayer + ObstacleLayer + InflationLayer | 延用三个层，启用未知区域追踪，规划避免未知区域。 |
| 圆形碰撞半径 | 0.5 m | 仅用于回放参数占位，实机根据机身、腿摆、传感器外伸和余量测量；全局/局部一致。 |

如果选用多边形 footprint，应以 `base_footprint` 为参考提供轮廓，并配套检查 DWB 的 `ObstacleFootprint` critic 及窄路碰撞。制动和前视距离须覆盖实际系统的处理延迟与物理停步距离，验证足端活动范围。全向速度需要 Go2 当前 gait 支持，纵向、横向、旋转能力均应与执行器参数一致。

回放示例的局部滚动地图沿用二维实时障碍思路，尚未将静态先验图加入局部层。进入真机自主导航前，应在局部滚动地图中融合已配准的静态图、验证未知格保持不可通行，并实测局部轨迹绕行是否始终在允许的地图区域内。Foxy StaticLayer 支持滚动地图场景，新增该层时需检查 `map_nav` 与 `odom_nav` 间的转换和层组合效果，避免清除动态障碍时擦除静态占据证据。[Foxy StaticLayer 源码](https://raw.githubusercontent.com/ros-navigation/navigation2/foxy-devel/nav2_costmap_2d/plugins/static_layer.cpp)

下面给出面向本项目的 **Foxy 参数差量示例**，合并到同版本默认配置中。示例用于隔离的回放/仿真阶段，`use_sim_time` 值由 launch 统一覆盖。当前感知配置采用仅标记模式，完成第 4.3 节的射线及动态障碍验证后再启用适用的清除策略。

```yaml
bt_navigator:
  ros__parameters:
    global_frame: map_nav
    robot_base_frame: base_footprint
    odom_topic: /odom_nav
    transform_tolerance: 0.3
    enable_groot_monitoring: false

planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    expected_planner_frequency: 5.0
    GridBased:
      plugin: "nav2_navfn_planner/NavfnPlanner"
      tolerance: 0.3
      use_astar: false
      allow_unknown: false

controller_server:
  ros__parameters:
    odom_topic: /odom_nav
    controller_frequency: 20.0
    min_x_velocity_threshold: 0.001
    min_y_velocity_threshold: 0.001
    min_theta_velocity_threshold: 0.001
    progress_checker_plugin: "progress_checker"
    goal_checker_plugin: "goal_checker"
    controller_plugins: ["FollowPath"]
    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.2
      movement_time_allowance: 20.0
    goal_checker:
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: 0.25
      yaw_goal_tolerance: 0.15
      stateful: true
    FollowPath:
      plugin: "dwb_core::DWBLocalPlanner"
      min_vel_x: -0.15
      max_vel_x: 0.20
      min_vel_y: -0.10
      max_vel_y: 0.10
      max_vel_theta: 0.40
      min_speed_xy: 0.0
      max_speed_xy: 0.20
      min_speed_theta: 0.0
      acc_lim_x: 0.4
      acc_lim_y: 0.3
      acc_lim_theta: 0.8
      decel_lim_x: -0.4
      decel_lim_y: -0.3
      decel_lim_theta: -0.8
      vx_samples: 12
      vy_samples: 9
      vtheta_samples: 12
      sim_time: 1.7
      linear_granularity: 0.05
      angular_granularity: 0.025
      transform_tolerance: 0.3
      xy_goal_tolerance: 0.25
      trans_stopped_velocity: 0.05
      short_circuit_trajectory_evaluation: true
      stateful: true
      critics: ["RotateToGoal", "Oscillation", "BaseObstacle", "GoalAlign", "PathAlign", "PathDist", "GoalDist"]
      BaseObstacle.scale: 0.02
      PathAlign.scale: 32.0
      PathAlign.forward_point_distance: 0.1
      GoalAlign.scale: 24.0
      GoalAlign.forward_point_distance: 0.1
      PathDist.scale: 32.0
      GoalDist.scale: 24.0
      RotateToGoal.scale: 32.0
      RotateToGoal.slowing_factor: 5.0
      RotateToGoal.lookahead_time: -1.0

local_costmap:
  local_costmap:
    ros__parameters:
      global_frame: odom_nav
      robot_base_frame: base_footprint
      transform_tolerance: 0.3
      rolling_window: true
      width: 4
      height: 4
      resolution: 0.05
      robot_radius: 0.50     # 初期占位，按实测足端包络替换
      update_frequency: 5.0
      publish_frequency: 2.0
      plugins: ["obstacle_layer", "inflation_layer"]
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: true
        observation_sources: scan
        scan:
          topic: /scan
          data_type: "LaserScan"
          marking: true
          clearing: false
          inf_is_valid: false
          expected_update_rate: 0.3
          obstacle_range: 2.5
          raytrace_range: 3.0
          min_obstacle_height: 0.0
          max_obstacle_height: 2.0
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        inflation_radius: 0.65
        cost_scaling_factor: 3.0

global_costmap:
  global_costmap:
    ros__parameters:
      global_frame: map_nav
      robot_base_frame: base_footprint
      transform_tolerance: 0.3
      resolution: 0.05
      robot_radius: 0.50     # 与 local_costmap 同一碰撞模型
      update_frequency: 1.0
      publish_frequency: 1.0
      track_unknown_space: true
      plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_topic: /map
        map_subscribe_transient_local: true
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: true
        observation_sources: scan
        scan:
          topic: /scan
          data_type: "LaserScan"
          marking: true
          clearing: false
          inf_is_valid: false
          expected_update_rate: 0.3
          obstacle_range: 2.5
          raytrace_range: 3.0
          min_obstacle_height: 0.0
          max_obstacle_height: 2.0
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        inflation_radius: 0.65
        cost_scaling_factor: 3.0

recoveries_server:
  ros__parameters:
    global_frame: odom_nav
    robot_base_frame: base_footprint
    transform_tolerance: 0.3
    recovery_plugins: ["wait"]
    wait:
      plugin: "nav2_recoveries/Wait"
```

上述服务器配置中的 `expected_planner_frequency` 是规划性能的期望频率，真实重规划周期由行为树控制。首版建议使用只包含规划和跟踪的行为树，在初始化和感知异常阶段避免自动旋转、后退等恢复运动。可在 `config/navigate_flat.xml` 中使用如下基本组织，发生错误时返回失败并由第 7 节的状态逻辑处理。其节点名称和结构基于 Foxy，本项目后续若启用恢复行为须同步调整 `recoveries_server` 插件及行为树。

```xml
<root main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <PipelineSequence name="NavigateWithReplanning">
      <RateController hz="1.0">
        <ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBased"/>
      </RateController>
      <FollowPath path="{path}" controller_id="FollowPath"/>
    </PipelineSequence>
  </BehaviorTree>
</root>
```

保留 Foxy 默认 `bt_navigator.plugin_lib_names` 中上述行为树节点需要的库，通过 launch 显式选择文件。源 XML 和插件依赖见 [Foxy 默认行为树](https://raw.githubusercontent.com/ros-navigation/navigation2/foxy-devel/nav2_bt_navigator/behavior_trees/navigate_w_replanning_and_recovery.xml)。

### 6.3 导航入口及速度话题

导航入口负责启动单独的 map_server、导航适配与健康状态节点、Nav2 navigation-only 和可选 RViz。Nav2 的 `map_nav → odom_nav` 由现有全局位姿计算得到，地图定位模式已经由本项目提供。

Foxy 原版 navigation launch 的控制器和恢复节点均发布相对话题 `cmd_vel`，建议项目自己的导航 launch 将两者一同重映射到 `/cmd_vel_nav`，并沿用原 launch 的 TF remap 和 lifecycle 节点列表。最后由执行管理节点输出 `/cmd_vel_safe`，真机 Sport 桥接收此话题。这样可以确认 Nav2 所有速度来源都经过同一执行入口。版本依据：[ControllerServer 速度输出](https://raw.githubusercontent.com/ros-navigation/navigation2/foxy-devel/nav2_controller/src/nav2_controller.cpp) · [Recovery 速度输出](https://raw.githubusercontent.com/ros-navigation/navigation2/foxy-devel/nav2_recoveries/include/nav2_recoveries/recovery.hpp)。

RViz 建议新增导航专用配置，Fixed Frame 设为 `map_nav`，显示 `/map`、两个 costmap、`/scan`、`/odom_nav`、`/plan` 和现有 `/prior_map`。导航目标通过 `/navigate_to_pose` action（`nav2_msgs/action/NavigateToPose`）提交，目标 `pose.header.frame_id=map_nav`。

当前持续定位器的 `/initialpose` 要求 `map` 下完整的 IMU 三维位姿，BTC 能直接提供此格式。若需要手动初始化，沿用现有定位入口并提供同样的完整三维位姿。导航 RViz 中 `map_nav` 下的 2D Pose Estimate 与该初始化接口的坐标和姿态定义不同，直接使用会被拒绝或产生错误初值。

## 7. 定位健康状态与 Go2 运动接口

### 7.1 当前定位能力及需补齐的状态

定位有效是路径执行的前提。现有 `/localization` 具有全局坐标修正，但定时重复发送旧时标的行为，以及配准失败后继续使用上次 `T_map_odom` 的行为，都需要导航执行端识别。BTC 的 `STANDBY` 状态也不能持续反映先验地图跟踪质量。

应将此前已有的[FAST-LIO 断流恢复与 MID360 逐点时标修复方案](src/btc_desc/docs/FAST-LIO断流恢复与MID360逐点时标修复方案.md)纳入导航实施顺序。该文档记录了 `t1.db3` 约 16～20 s 的断流故障，以及其中一对相邻里程计出现 8.43 m 跳变的历史现象。当前代码的 `mid360_handler()` 仍在根据扫描线方位角估计点时标，恢复说明中的 `LOST`、会话/epoch 以及重初始化服务尚需实现。导航接入初期可以通过回放复现并正确停止运动输出，自动恢复导航则依赖定位恢复能力。

建议使用统一的导航状态管理节点 `nav_supervisor`。沿用 BTC 已有状态，并辅以 FAST-LIO 局部状态、持续地图校正状态及感知时效。可以先通过适配端和定位端少量只读诊断输出实现监测，同时与已有断流修复方案接口保持一致。

| 检查对象 | 判定方法 |
| --- | --- |
| 初始化 | BTC 交接成功，收到来自真实持续定位节点的有效 `/localization`，三维和导航 TF 已建立。手动初始化采用同等地图定位质量检查。 |
| 局部 LIO | `/Odometry` 新测量时标持续前进、间隔与位姿变化合理、局部追踪健康。传感器断流、时间回跳或超出实际机器人运动能力的增量使状态失效。 |
| 全局定位 | 最近可信地图匹配的测量时标、内部 fitness/RMSE、连续失败次数及新旧 `T_map_odom` 差异。建议在 `run_global_localization()` 的成功和失败路径暴露这些信息，区分最近一次校正与重复输出的位姿。 |
| 平面适配 | 重力基准、安装标定、同帧里程计和全局位姿匹配正确，TF 可用且 `/odom_nav` 速度已就绪。 |
| 障碍物感知 | 原始点云、`/scan` 的测量时标与接收时效、有效点和观测覆盖、TF 转换成功，代价地图已有效更新。 |
| 运动控制 | 活动任务和控制权有效，速度指令有限且未超时，急停与 Go2 运动服务状态正常。 |

初步调试可从以下时效阈值开始，随后依据实际帧率、延迟、场地和制动能力测定。

- 10 Hz 雷达及局部里程计的异常间隔从 0.30 s 开始检查，与已有断流方案的故障触发量级一致。真实数据覆盖不足时应据实失效。
- `/scan`、局部和全局位姿使用新测量时标评判持续更新，收到的数据还应在当前时间域允许的延迟内。`/localization` 即使达到约 50 Hz 接收频率，也必须检查不同的测量时标。
- 持续定位名义校正周期为 2 s，可从最近可信校正 4～6 s 的监测窗口开始评估，依据实际处理耗时和漂移容限确定，避免把预测位姿当作新的成功地图匹配。
- 运动指令接收超时可从源工程的 0.5 s 开始验证，并结合真实停步距离缩短。该超时及执行端检测使用单调时钟，即使 `/clock` 停止也能触发。

初始化阶段维持等待状态。只有地图、局部与全局 TF、速度反馈、实时障碍和执行器控制权均有效时才允许进入导航执行状态。若出现全局校正跳变、局部重置、先验匹配长期失效、传感器掉线或导航 action 取消，立即清除已缓存速度，并通知 Nav2 暂停/取消导航任务，由运动端请求停步。恢复时要求重新核对定位和代价地图，使用新路径、有效任务和新收到的速度指令。已有断流方案实现前，可以在安全停机后重新启动整组定位和导航节点进行再定位。

建议由管理节点持有 `NavigateToPose` action client 或跟踪该 action 的实时任务状态，关联当前任务标识和速度执行权限。利用 lifecycle 状态、costmap 更新及观测时标检查导航输入。地图和 costmap 发布频率只是辅助信息，观测有效性仍由源点云、扫描和 TF 的状态单独监测。任务取消、替换或节点重启时，旧任务的缓存与执行许可立即失效。

### 7.2 源工程 Go2 运动桥及本机接入方式

源 `bridge/src/nav_to_go.cpp` 接收 Twist，把三个分量编码到 Go2 高层 Sport Move 请求中。宇树官方提供 ROS 2 `unitree_api/msg/Request` 请求接口，目标为 `/api/sport/request`，可订阅运动状态及请求响应验证结果。[Unitree ROS 2 官方接口与运动状态](https://github.com/unitreerobotics/unitree_ros2)

| 内容 | 源实现 |
| --- | --- |
| 前后、横移、转向 | `linear.x`、`linear.y`、`angular.z`，分别编码为 JSON 的 `x`、`y`、`z`。 |
| Move | `header.identity.api_id=1008`，`parameter` 包含三个速度。 |
| StopMove | API ID 1003。 |
| SwitchJoystick | API ID 1027，源默认启动时会请求关闭内置手柄。 |
| 发送频率 | Move 使用 50 ms 周期（20 Hz）。 |
| 超时 | 单调接收时钟超过 0.5 s 后，源发送一次零 Move 和 StopMove。 |
| 源速度限幅 | 最大 vx=0.5、vy=0.3 m/s，wz=0.8 rad/s。源最小非零偏航速率补偿为 0.32 rad/s。 |

API ID 已与 [Go2 SDK 官方 Sport API 常量](https://raw.githubusercontent.com/unitreerobotics/unitree_sdk2/main/include/unitree/robot/go2/sport/sport_api.hpp) 核对。实际 Go2 型号、固件、已安装 DDS 消息和运动模式仍需通过目标机器人确认。

本仓库尚未集成运动包。若直接使用 Unitree ROS 2，建议从官方 `unitree_ros2` 获取与机器相容的 `unitree_api`、`unitree_go`，作为可选真机依赖接入。源工程的 unitree_api CMake 还依赖 `rosidl_generator_dds_idl`。当前本机 ROS 安装只有默认 Fast DDS 相关 RMW，真机 Sport 通信按 Unitree 的 Foxy/CycloneDDS 兼容方案配置，实际网络接口、域 ID 和服务可见性以连接测试为准。原项目的 `ROS_LOCALHOST_ONLY=1` 适用于本地回放及计算节点之间通信，当 Sport 请求需要跨主机传输时需使用相应 DDS 网络配置。[Unitree ROS 2 安装说明](https://github.com/unitreerobotics/unitree_ros2)

### 7.3 运动桥接口设计

建议在独立的可选 `go2_sport_bridge` 包实现真机执行，导航适配及回放无需依赖 Unitree 消息包。数据通路为

```text
/cmd_vel_nav (Twist)
    → nav_supervisor（状态、控制权、限速、加减速、指令时效）
    → /cmd_vel_safe (Twist)
    → go2_sport_bridge（20 Hz Sport 请求、独立看门狗）
    → /api/sport/request (unitree_api/msg/Request)
```

执行规则如下。

- 速度输入对应 `base_footprint` 的 x 前、y 左、z 正偏航。根据 Go2 当前运动方式，实测运动方向、角速度正负、控制中心、执行频率及有效限速。若机器人控制接口基准不同，在桥中进行对应坐标和单位转换。
- 规划器和执行端采用一致的最大平移向量速度、分轴速度、加减速度、偏航速度。输入 NaN/Inf 时拒绝执行。源代码强制的 `min_vyaw=0.32` 首版关闭或设为 0，实测死区之后再决定补偿，否则可能使末端姿态无法收敛。Foxy 中需要的速度平滑功能可由执行管理节点实现，并核对停步时效。
- 真机入口默认 `motion_enabled=false`，回放模式仅记录速度和模拟停止结果。启动时保持既有手动控制权。自动控制的接管和释放由机器的实际控制接口明确管理，急停应独立可操作。
- `nav_supervisor` 和运动桥各自检查最新消息时效。取消导航目标、失去定位、障碍物感知掉线或控制权失效均触发停步。Foxy 上游 Twist 不含 header，靠接收时效、当前 action 状态和任务代次共同约束执行。管理节点只在新的上游指令仍有效时转发，必要时在内部附加任务代次或时标。运动桥使用独立的单调时钟看门狗和控制许可，连续收到相同数值不能代替上游指令与任务状态的有效性检查。恢复后等待新的运动指令和有效任务。
- 通过官方 Sport response 和 `/sportmodestate` 或 `/lf/sportmodestate`（实际可见的运动状态话题）确认 gait、错误与速度反馈，通过实测核对 StopMove 后实际速度降到停止状态。进程崩溃或 DDS 断连时需验证机器端独立停止能力，而源节点析构函数和单次 StopMove 的成功投递不足以覆盖所有故障。

先在模拟消息接收器检查 Sport 请求编码、限幅、超时及停步事件，再进入真实 robot control 环境。真机默认保持高层 Sport 模式，避开直接电机控制路径。

## 8. 建议新增的工程结构

现有 `FAST_LIO`、`btc_desc`、`fast_robust_icp`、`prior_map_localization`、`livox_ros_driver2` 和 `ros2bag_extract` 仍承担其原有定位和数据功能。新增一个 ROS 2 功能包管理导航配置、适配节点及其工具。

```text
src/go2_navigation/
├── CMakeLists.txt
├── package.xml
├── src/
│   ├── nav_adapter.cpp              # 同帧位姿、水平 TF、odom_nav、scan
│   └── nav_supervisor.cpp           # 导航可用性、速度调节和执行入口
├── config/
│   ├── adapter.yaml                 # 本机外参、地面、扫描参数和状态阈值
│   ├── nav2_foxy.yaml               # 基于本机 Foxy 的完整 Nav2 参数
│   ├── navigate_flat.xml            # 首版平面导航 BT
│   └── navigation.rviz
├── launch/
│   ├── navigation.launch.py         # 适配 + map_server + navigation-only
│   └── navigation_replay.launch.py  # 使用已有定位 + 统一回放时钟
├── scripts/
│   ├── build_nav_map.py             # 离线 PCD/观测 → PGM/YAML + alignment
│   └── replay_with_clock.py         # Foxy 下带 /clock 的录包回放
└── test/                           # TF、地图、scan 与失效停止的验证用例

src/go2_sport_bridge/               # 真机阶段再接入，依赖 Unitree 官方消息/接口
```

建议 `go2_navigation` 采用现有工作区的 `ament_cmake` 构建方式，使用 C++17、Eigen、rclcpp、tf2_ros、geometry_msgs、nav_msgs、sensor_msgs、diagnostic_msgs 等现有基础能力。Python 离线/回放工具可使用 `rclpy`、`rosgraph_msgs`、NumPy 及本仓库 `ros2bag_extract` 的数据解析能力。按实际 launch 引用声明 `nav2_bringup`、`nav2_map_server`、`nav2_msgs`、`nav2_lifecycle_manager`、现有定位包和 RViz 的运行依赖。

建议总入口至少提供参数 `map_yaml`、`map_alignment`、`adapter_params`、`nav2_params`、`use_sim_time`、`rviz`、`motion_enabled`。回放入口同时提供 `bag_file`、`relocalization_params`。数据文件使用明确的路径，并在启动检查中验证配套地图、标定和参数。启动顺序以同一时间域的真实状态数据就绪为准。

若需要扩展现有定位节点的输出，建议优先添加以下小接口，复用既有滤波估计与匹配结果。下表话题均为拟新增接口，可与已有断流修复方案最终定义统一。

| 建议接口 | 发布者及消息 | 用途 |
| --- | --- | --- |
| `/lio/gravity` | FAST-LIO，`geometry_msgs/msg/Vector3Stamped`，`camera_init` | 当前滤波器中的重力向量。在可信初始化状态下建立 `T_O_C`。 |
| `/lio/lidar_in_body` | FAST-LIO，`geometry_msgs/msg/TransformStamped`，`body → livox_frame` | 同一去畸变帧实际使用的雷达外参，供扫描原点计算。 |
| `/lio/status` | FAST-LIO，`DiagnosticArray` | 局部健康状态、采集时标、断流/重置原因以及恢复版本信息。 |
| `/prior_map_localization_node/status` | 持续定位节点，`DiagnosticArray` | 最近参与校正帧、最近可信校正时标、配准质量、连续失败及初始化/恢复状态。 |
| `/nav_adapter/status`、`/nav_supervisor/status` | 新导航节点，`DiagnosticArray` | 时标匹配、标定、局部速度、扫描健康、任务及执行状态，便于验收。 |

首版可以从同一会话经过核准的静止测量取得重力基准，实际变动的 LiDAR 外参则优先使用同帧状态。定位和感知的健康信息用于真实闭环的失效响应。

## 9. 分阶段实施与启动

### 阶段 A — 复现本项目已有定位

在任何导航代码改动前记录现有定位的频率、时标、TF、BTC 交接结果和先验地图配准表现。推荐从目前已有的 `t2.db3` 开始，`t1.db3` 留作故障回归。

下面的命令是当前仓库已经具备的功能。分别开终端并处于工作区根目录，统一设置一个本机测试 ROS 域（示例 117）。等前三个节点已等待传感器/初值后启动回放。

```bash
cd /home/rex/project/unitree_go2
export ROS_DOMAIN_ID=117

# 终端 A：先验地图持续定位
bash ./1-prior_relocalization.sh

# 终端 B：FAST-LIO
bash ./2-lio_relocalization.sh

# 终端 C：BTC 在线全局重定位
bash ./3-btc_relocalization.sh

# 终端 D：现有地图/定位 RViz
bash ./4-rviz_relocalization.sh

# 终端 E：当前 t2 录包
bash ./5-play_relocalization.sh
```

以上各终端分别执行同样的 `cd` 与 `export`。也可通过 `source scripts/relocalization_env.bash` 后显式运行 `ros2 bag play data/go2/t2.db3 --topics /livox/lidar /livox/imu`。确认 `/Odometry`、`/cloud_registered_body` 与 `/cloud_registered` 同帧，BTC 正常交接，已有 `map → camera_init → body` 连通，并且 `/localization` 的不同测量时标前进。

### 阶段 B — 完成坐标适配、障碍物扫描和离线地图

1. 在建图和回放样本中核实重力方向、本机安装外参和 Go2 控制中心。确定数据对应的 `T_map_nav_map`、导航区域及地图版本，保存到 `alignment.yaml`。
2. 编写 `nav_adapter`，实现第 3 节的局部与全局投影、速度推导及第 4 节的当帧 LaserScan。初期可用静止及姿态变化的固定输入检验数学，再接真实录包。
3. 实现 `build_nav_map`。使用 `map.pcd`、配准一致的建图轨迹和真实观测制作 `data/go2/nav_map/map_nav.yaml`、`map_nav.pgm`，验证已知点映射与三态读回。
4. 让现有定位继续正常输出，同时检查 `/odom_nav`、`/scan`、二维 TF 和原始三维分支。按第 7 节记录导航就绪、测量时效及失效原因。

新包及参数落地后，可使用下列建议构建入口。依赖及新包名称对应第 8 节的设计。

```bash
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-up-to go2_navigation
source install/setup.bash
```

### 阶段 C — 统一录包时钟并接入 Nav2

当前 Foxy 的 `ros2 bag play --help` 中没有 `--clock`，且仓库录包保存的是历史消息时标。当前定位独立运行时使用墙钟驱动处理，但对 Nav2，历史 TF 与当前系统时刻可能相差很大，导致 TF 过期和 costmap 无法正常更新。需要让完整导航回放使用一致的时间基准。

建议实现 `replay_with_clock.py`，使用本地 sqlite3/rosbag2 读取能力回放原始雷达和 IMU，通过 `rosgraph_msgs/msg/Clock` 发布录包时间。

```text
按 storage timestamp 顺序读取 /livox/lidar 和 /livox/imu
开始时以首条记录作为回放时钟起点，默认实时 1x
用 monotonic clock 调度读包和 /clock 发布（建议 100 Hz 或足够细的频率）
/clock 取当前回放的记录时间轴，按比例前进，不因缺少雷达/IMU 消息而停滞
原样发布传感器 header stamp 和点云逐点时间字段
播放结束或暂停后，停止推进模拟时间，运动看门狗仍依据单调接收时钟
重新播放时清除旧时标缓存并重建定位/导航会话
```

本次抽查 `t2.db3` 各话题最初 30 条记录，storage timestamp 与原 header 的中位差约为 IMU 0.00059 s、LiDAR 0.1057 s。这说明记录时间轴和传感器时间大致处于同一基准，LiDAR header 早于整帧接收。具体最大延迟、LIO 输出时标及 TF 超时仍需回放测定。尽量保留历史采集时标，避免还需同步改写 MID360 点内绝对时间字段。

回放模式下，FAST-LIO、BTC、持续定位、导航适配、map_server、Nav2 及 RViz 统一设置 `use_sim_time=true`。现有 `fast_lio/mapping.launch.py` 已支持该参数，持续定位及 BTC launch 目前没有将它作为公开的 launch 参数，新增回放入口时需把统一设置传入相应 Node 或扩展原 launch。实时模式使用 `use_sim_time=false`。定位和执行健康的断流检测始终保留单调时钟的接收时效判定。

在新的回放 launch 尚未合并原定位入口时，也可以在同一工作区环境中分别以现有可执行文件启动这些定位节点，并直接传递时间参数（各命令使用独立终端）。

```bash
ros2 run prior_map_localization prior_map_localization_node --ros-args \
  --params-file "$PWD/src/prior_map_localization/config/localization.yaml" \
  -p use_sim_time:=true

ros2 launch fast_lio mapping.launch.py \
  config_file:=mid360_localization.yaml rviz:=false use_sim_time:=true

ros2 run btc_desc btc_relocalization_node --ros-args \
  --params-file "$PWD/src/btc_desc/config/relocalization_t1.yaml" \
  -p setting_path:="$PWD/src/btc_desc/config/config_outdoor.yaml" \
  -p use_sim_time:=true
```

准备好地图和正确的坐标适配后，可以在独立终端先验证 Foxy 的基础 map_server 与 navigation-only 入口。下列两段是原生 Nav2 的启动示例，假设第 5、6 节中的地图和配置文件已生成，且上游已在本地隔离的测试域运行和发布 `/clock`、地图定位、二维 TF 及感知。

```bash
source /opt/ros/foxy/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=117

# 终端 F：地图服务器，frame_id 对应二维地图坐标系
ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:="$PWD/data/go2/nav_map/map_nav.yaml" \
  -p frame_id:=map_nav -p topic_name:=/map -p use_sim_time:=true
```

```bash
# 终端 G：同样的 ROS 环境下激活地图服务器
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate

# 等 TF、地图与 /scan、/odom_nav 就绪后启动导航
ros2 launch nav2_bringup navigation_launch.py \
  use_sim_time:=true autostart:=true map_subscribe_transient_local:=true \
  params_file:="$PWD/src/go2_navigation/config/nav2_foxy.yaml" \
  default_bt_xml_filename:="$PWD/src/go2_navigation/config/navigate_flat.xml"
```

此原生 Nav2 调试入口使用其默认速度话题 `/cmd_vel`，在本机测试域观察即可。项目自定义 navigation.launch.py 使用第 6.3 节的 `/cmd_vel_nav` remap，把该步骤、map_server 的独立 lifecycle manager 及适配节点组织起来。地图服务器的参数依据 [Foxy map_server 实现](https://raw.githubusercontent.com/ros-navigation/navigation2/foxy-devel/nav2_map_server/src/map_server/map_server.cpp)。

实现后的统一回放入口可使用以下形式（拟新增的 launch 接口）。它负责初始化 ROS 时钟、地图与已有定位，在得到有效导航数据后激活 Nav2，默认使用本地速度观测。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=117
ros2 launch go2_navigation navigation_replay.launch.py \
  bag_file:="$PWD/data/go2/t2.db3" \
  relocalization_params:="$PWD/src/btc_desc/config/relocalization_t1.yaml" \
  map_yaml:="$PWD/data/go2/nav_map/map_nav.yaml" \
  map_alignment:="$PWD/data/go2/nav_map/alignment.yaml" \
  use_sim_time:=true motion_enabled:=false
```

在导航 RViz 中使用 Nav2 Goal 提交位于已验证自由区域的目标点，并观察 `/plan`、局部/全局 costmap 和 `/cmd_vel` 或项目约定的 `/cmd_vel_nav`。录包轨迹独立于 Nav2 指令，主要验证感知定位与规划控制输出是否可用。闭环到达验证需要能够响应 cmd_vel 的仿真或真机。

### 阶段 D — 验证定位故障与运动管理

使用 `t1.db3` 及人工断流、时间跳变、观测遮挡、导航目标取消等场景验证第 7 节状态逻辑。补齐持续地图定位的健康诊断和局部 LIO 时效判定，优先落实已有断流恢复方案。使用模拟运动接收器验证 `/cmd_vel_safe` 在有效任务中的输出、超时停机与重复过期指令处置。

### 阶段 E — 实时传感器及真机运动

1. 参照本仓库 [MID360 实时采集说明](src/livox_ros_driver2/docs/mid360-network-setup.md) 启动一个实时 PointCloud2 驱动。例如先使用现有 `ros2 launch livox_ros_driver2 rviz_MID360_launch.py` 检查类型和帧率，正式 launch 可将该驱动的 `xfer_format=0` 配置用于无 RViz 启动。配套使用 `mid360_localization.yaml`。
2. 使用同一实际时钟和已校准的地图版本，启动现有重定位、持续定位、导航适配、map_server 与 Nav2，先确认实时环境下的目标和路径正确，检查同时运行 ICP、LIO 和 Nav2 时的处理性能。
3. 配置并验证 Unitree DDS 通信，测量 Go2 机体控制点、真实 gait 下的速度及制动/停步表现。接入可选 Sport 桥，在测试模式验证请求编码、控制释放和停止能力。
4. 在确认可通行的受控平坦场地，由操作者接管和独立停机，启用最低经过验证的可控速度。依次验证短距离前进、横移（如果 gait 支持）、原地转向、停止、小范围目标和有障碍的路径跟踪，最后测试动态障碍和异常失效。

## 10. 验收标准

### 10.1 运行时检查命令

下列命令适用于 Foxy。使用与测试节点一致的 ROS 域、时间设置和环境，TF 图工具在 Foxy 中的可执行文件名为 `view_frames.py`。

```bash
export ROS_DOMAIN_ID=117  # 与本次测试保持一致
source scripts/relocalization_env.bash
ros2 node list
ros2 topic list -t

ros2 topic hz /Odometry
ros2 topic info -v /cloud_registered_body
ros2 topic echo /btc_relocalization_node/status
ros2 topic echo /localization --no-arr

ros2 run tf2_ros tf2_echo map camera_init
ros2 run tf2_ros tf2_echo map_nav odom_nav
ros2 run tf2_ros tf2_echo odom_nav base_footprint
ros2 run tf2_ros tf2_echo base_footprint scan_nav
ros2 run tf2_tools view_frames.py

ros2 topic info -v /odom_nav
ros2 topic echo /odom_nav --no-arr
ros2 topic hz /scan
ros2 topic echo /map --no-arr --qos-reliability reliable --qos-durability transient_local

ros2 lifecycle get /map_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 action list -t
ros2 topic info -v /cmd_vel_nav
```

回放时 TF 检查工具需要读取相应 ROS 时间，按使用的 Foxy 工具支持情况传入 `--ros-args -p use_sim_time:=true` 或使用已配置的 RViz/测试节点。以上工具主要用于检查消息类型、发布/订阅关系和 TF 可达性。数值验收要在同一消息时标下检查 TF 和数据，尤其不能以 `/localization` 的接收次数替代有效新帧数量。

### 10.2 分阶段测试表

| 编号 | 场景与方法 | 通过标准 |
| --- | --- | --- |
| A1 | 原始 `t2.db3` 定位回放 | BTC 交接后得到有效的 `/localization` 和原三维 TF，同帧点云在地图中叠合，记录时标、定位状态、配准质量和耗时。 |
| B1 | 用已知 SE(3) 倾斜姿态和杆臂变换测试水平投影 | x、y、yaw 及杆臂补偿符合解析结果。`T_map_nav_odom_nav × T_odom_nav_base_footprint` 与投影全局位姿在 1 mm、0.01° 数值容差内一致。 |
| B2 | 在连续局部路径中注入全局校正，另测 yaw 跨 ±π | 全局 TF 更新，`/odom_nav` 的平面位姿和推导速度保持局部连续。角速度无跨界尖峰。每个 TF 子帧只有一个合法发布关系。 |
| B3 | 固定点云、不同机体 roll/pitch、高低障碍及自体点 | 同一角度输出最近有效距离，空角保持未知，角度范围与数组长度一致。点云变换后墙面位置与真实场景一致，自体点和高度过滤符合预期。 |
| B4 | 二维地图和校准校验 | 可见墙面/地面投影与至少数个分布在场地中的已知点及机器人轨迹叠合，PGM 行方向、原点、尺度正确，地图读回包含预期的 -1、0、100。记录误差与实际地图分辨率。 |
| C1 | Foxy Nav2 接入及时钟 | lifecycle 节点进入 active，导航 TF 和 `/map`、`/odom_nav`、`/scan` 的时效及 QoS 相容。无持续 TF 过期、地图收不到或 odom 订阅缺失问题。 |
| C2 | 回放中规划短目标 | 全局路径位于已验证自由区域，规划出的障碍绕行符合地图，局部 costmap 与 `/scan` 对齐，速度方向和范围符合配置。保留实际 `/plan`、costmap 和速度记录。 |
| C3 | 受控模拟动态障碍、传感器遮挡与清除 | 障碍能够标记并影响局部轨迹，只有已验证的自由观测能够清除相应标记。观测不足时执行入口暂停，静态地图未知区域不会因灰度编码被误判为自由。 |
| D1 | `t1.db3` 已知断流、时间停滞、局部位姿跳变 | 检测到失效后在规定时效内禁止非零 `/cmd_vel_safe`。重复发送的历史 `/localization` 或旧速度不会恢复执行。记录失效的准确时标及停止请求。 |
| D2 | 全局地图匹配长期失败、重定位跳变及 action 取消 | 状态能够进入暂停/停止，缓存指令清除。恢复只在新定位、有效扫描及新任务/指令确认后发生。 |
| D3 | 模拟执行器收到 NaN、超过限幅的输入，指令中断、DDS 断开或桥异常 | 无无效数值下发，限幅与超时逻辑正确。真实通信中断的物理停机由阶段 E 验证。 |
| E1 | 真机控制基准测试 | Go2 前进、横移（支持时）、旋转的正负方向及反馈与 ROS 机体系一致，实际速度与命令相容，停止距离及独立急停实测通过。 |
| E2 | 响应实际速度输入的闭环仿真或真机短路径 | 机器人能从有效初始位置到达目标，最终的位置、航向和停稳情况符合经调定的目标容差。录包 C2 作为离线规划证据。 |
| E3 | 真机目标取消、障碍突发、定位/传感器或控制通信失效 | 在测定的停步时间和距离内停止，控制权按约定释放，可人工介入。记录实测响应和现场状态。 |

验收时还需记录处理性能。当前 `scripts/relocalization_env.bash` 设置 `OMP_NUM_THREADS=2`，全局配准可能与 DWB、costmap 和点云适配争用 CPU。观察 LIO 新时标输出、ICP 延迟以及控制周期实际耗时，按性能结果调整采样数、区域大小、更新频率或部署方式。优先确保定位数据时效、障碍物覆盖和控制稳定。

### 10.3 常见问题定位

| 表现 | 优先检查 |
| --- | --- |
| LIO 一直等待雷达数据 | `/livox/lidar` 实际消息类型和 `lidar_type=4`，驱动 UDP 配置，IMU 数据覆盖与 QoS。 |
| `/Odometry` 正常而 `/localization` 没有新时标 | `/initialpose` 是否正确交接，BTC `/status`，先验图路径和节点是否收到同帧原始里程计、`/cloud_registered`。 |
| RViz 的 Nav2 机器人姿态倾斜或地图不重合 | 查对应会话的重力方向、`T_map_nav_map` 与适配节点内部 `T_odom_nav_camera_init` 的方向，检查 `T_I_B`、PGM y 轴方向和地图原点。 |
| costmap 报 TF extrapolation 或数据过期 | 所有节点的 `use_sim_time`、`/clock` 来源、袋中消息与记录时间差，以及适配节点同帧缓存和 TF 发布时标。 |
| map_server 文件可读但 global costmap 无地图 | map_server 是否 active，`frame_id=map_nav`，`map_topic=/map`，以及 Foxy launch 的 `map_subscribe_transient_local:=true`。 |
| 地图内大片未知区域被 NavFn 规划穿过 | 核对 `/map` 实际数组三态和 PGM 灰度阈值、全局 costmap `track_unknown_space`、NavFn `allow_unknown`。 |
| DWB 未利用横移或速度反馈一直为 0 | 查看 controller_server 的真实 odom_topic、twist 分量及 QoS，确认 `min_y_velocity_threshold` 和采样范围，检查执行模式是否支持横移。 |
| 障碍物始终残留或过早消失 | 核对 `marking`/`clearing`、扫描原点、数据覆盖及 `inf_is_valid`，确认使用 Foxy 的 `obstacle_range` 和 `raytrace_range`。 |
| Nav2 正常输出但真机无控制响应 | `/cmd_vel_nav` 到 `/cmd_vel_safe` 的健康与控制权状态、桥的命令时效、Unitree API 版本、DDS 网络、实际 Sport 服务和反馈。 |

## 11. 实施时仍需用户或现场数据确认的参数

| 参数 | 需要的依据 |
| --- | --- |
| IMU、MID360、Go2 控制中心的真实外参 `T_I_B`、雷达实际 `T_I_L` | 物理测量、标定结果及点云/机体方向验证。 |
| `T_map_nav_map`、地图区域、地面模型 | 对应当前 `map.pcd` 的建图重力方向、现场几何、可通行区域及路线范围。 |
| 自体过滤、高度带、真实传感器覆盖 | 正常站姿和 gait 下的机体及腿、低矮障碍、遮挡和地面起伏实测。 |
| robot_radius 或 footprint、膨胀半径和代价 | 本机运动包络、实际通道宽度、传感器和制动测试。 |
| Go2 控制模式、速度/加速度/死区和反馈 | 机器人型号、固件、运动能力、Sport 服务和独立停步能力。 |
| Foxy Nav2 的具体安装版本与本机实时性能 | 软件源或源码构建版本、全链路回放和实时处理延迟测量。 |

首轮移植的优先交付物是同现有三维定位严格对齐的水平 TF、有效 `/odom_nav`、实时 `/scan`、由先验 PCD 派生并验证的二维地图和可在 Foxy 运行的 Nav2 入口。这样能够在现有 t2、t1 等录包上逐项验证导航数据流及故障处置，再把经过验证的速度输出接入实际 Go2。
