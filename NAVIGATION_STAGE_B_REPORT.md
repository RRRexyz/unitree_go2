# 导航移植阶段 B 实现与验收报告

日期为 2026-12-23，依据 [导航移植指南](NAVIGATION_PORTING_GUIDE.md) 第 3～5、7、9 节及 [阶段 A 验收结果](NAVIGATION_STAGE_A_REPORT.md)。

**阶段 B 的离线实现、编译及 B1～B4 验收已完成。** 新增 `go2_navigation` 功能包，完成水平导航坐标、局部速度、实**g**时 LaserScan、三态静态地图及状态诊断。完整 `t2.db3` 回放中，原三维定位的 A1 检查再次通过，二维导航数据检查也通过。

本阶段使用用户确认的参考安装外参及录包几何标定。机体控制中心的实机外参待后续测量，适配节点明确发布 `body_calibration_verified=false`，离线数据就绪由 `ready_for_replay` 表示。

2026-12-25 更新了默认二维地图，覆盖及多帧占据复验见[第 7 节](#7-自动覆盖与多帧去噪复验)。第 3～4 节记录首轮地图及回放基线。

## 1. 实现和接口

| 功能 | 实现 |
| --- | --- |
| FAST-LIO 同帧状态输出 | [laserMapping.cpp](src/FAST_LIO/src/laserMapping.cpp) 发布滤波器实际重力及 LiDAR→IMU 外参，时标与 `/Odometry` 相同 |
| 平面投影、速 度及感知 | [nav_adapter.cpp](src/go2_navigation/src/nav_adapter.cpp)、[navigation_geometry.cpp](src/go2_navigation/src/navigation_geometry.cpp) |
| 地图版本及固定标定校验 | [alignment.cpp](src/go2_navigation/src/alignment.cpp) 校验 frame、四元数、重力变换、PGM/YAML 参数与 SHA-256 |
| 离线地图构建 | [build_nav_map.py](src/go2_navigation/scripts/build_nav_map.py)、[build_map.py](src/go2_navigation/go2_navigation/build_map.py) |
| 地图读取与预览 | [map_io.py](src/go2_navigation/go2_navigation/map_io.py)、[nav_map_preview.py](src/go2_navigation/scripts/nav_map_preview.py) |
| 配置及启动 | [adapter.yaml](src/go2_navigation/config/adapter.yaml)、[map_build.yaml](src/go2_navigation/config/map_build.yaml)、[nav_adapter.launch.py](src/go2_navigation/launch/nav_adapter.launch.py) |

新增或适配的话题如下。

| 话题 | 消息类型 / 坐标系 |
| --- | --- |
| `/lio/gravity` | Vector3Stamped，camera_init，向下的实际滤波器重力 |
| `/lio/lidar_in_body` | TransformStamped，body → livox_frame，实际逐帧外参 |
| `/odom_nav` | Odometry，odom_nav → base_footprint，reliable / volatile |
| `/scan` | LaserScan，scan_nav，SensorDataQoS |
| `/nav_adapter/status` | DiagnosticArray，配对、测量时效、速度、感知和标定状态 |
| `/map` | OccupancyGrid，map_nav；可选阶段 B 预览节点，reliable / transient-local |

实测 TF 树的每个子帧均只有一个父帧。

```text
map_nav
├── map
│   └── camera_init
│       └── body
│           └── base_link
└── odom_nav
    └── base_footprint
        └── scan_nav
```

`T_odom_nav_camera_init` 在适配节点中根据首个有效同帧重力与里程计冻结。局部平面位姿使用补偿机体杆臂后的局部 LIO 估计，全局二维变换由同一测量时标的局部、全局位姿求得。新增动态 TF 与 `/odom_nav`、`/scan` 均使用原始 LIO 测量时间。

## 2. 标定与输入数据核对

### 2.1 重力和地图原点

从原始建图录包 `/home/rex/data/go2/map.db3` 的前 200 条 IMU 消息得到归一化向上方向。

| 样本 | 向上方向 | 与原始 +Z 夹角 |
| --- | --- | ---: |
| 建图 map.db3 | (-0.378165, -0.014832, 0.925619) | 22.238° |
| 回放 t2.db3 | (-0.395118, -0.046293, 0.917463) | 23.442° |
| 回放首个有效 FAST-LIO 滤波器状态 | (-0.393557, -0.041512, 0.918363) | 约 23.3° |

建图开始附近的原始观测地面拟合显示 LiDAR 距地约 0.54 m，结合建图初始位姿，将固定导航原点选在原始 map 原点沿重力方向约 0.50 m 下方。使用原始 map 的 +X 在水平面中的投影确定水平地图方向。

最终 `T_map_nav_map` 随地图保存在 [alignment.yaml](data/go2/nav_map/alignment.yaml) 中。

| 参数 | 数值 |
| --- | --- |
| 原始 map 中的导航原点 | (0.18908256, 0.00741610, -0.46280967) m |
| `T_map_nav_map` 平移 | (0, 0, 0.50) m |
| 四元数 XYZW | (-0.00786113, 0.19268767, 0.00154372, 0.98122744) |

t2 前五个静止或近静止的局部扫描中，IMU 至近场地面的估计高度约 0.487 m。因此回放使用 0.487 m 作为 `odom_nav` 的初始地面参考，并逐帧利用近场实际地面观测更新用于高度筛选的水平地面高度。

### 2.2 参考机体外参

参考源工程 `/mnt/g/AAproject/navigation/bridge/config/lidar_tf.yaml` 中的 `T_base_link_livox_frame`，其平移为 (0.25778, 0, 0.50) m、RPY 为 (-0.0166, 0.3876, 0) rad。该安装旋转预测的向上方向和建图起始 IMU 向上方向相差约 0.033°，与已有录包倾角一致。

结合本项目 MID360 名义 `T_body_livox_frame` 后，参考 `T_body_base_link` 为

```yaml
translation: [-0.0606738122, -0.0139887517, -0.5161446942]
quaternion_xyzw: [0.0081445262, -0.1925825048, -0.0015984715, 0.9812456830]
```

固定杆臂使用该参考标定，扫描原点计算使用 FAST-LIO 当帧实际外参。完整回放中在线 LiDAR→IMU 平移相对名义值的最大变化为 0.113 m、旋转最大变化为 1.789°，说明读取逐帧外参具有实际意义。机体前向、安装杆臂、自体包络和实际控制中心仍需实机测量，因此本阶段采用仅标记的感知验证方式。

### 2.3 建图数据一致性

| 校验 | 实测结果 |
| --- | --- |
| `btc_input/map/btc_db.bin` 与项目数据库 | SHA-256 完全一致 |
| 3,100 条提取位姿与建图 /Odometry 加名义外参 | 最大时差 29.78 ms，平移误差 < 10⁻⁹ m，旋转误差 < 2×10⁻⁶° |
| 原始建图雷达帧与提取 PCD | 5 个分布样本的原始时标和抽样 XYZ 一致 |
| 20 帧选区内原始扫描转入 map 后与完整 PCD 最近邻配准核验 | 0.30 m 内点率最低 97.96%，中位 99.92% |
| 建图始端地面与地图原点 | 原始扫描、PCD 均支持约 0.50 m 的地面平移 |

先验 PCD、BTC 库、原始建图录包、建图里程计录包、提取轨迹和生成参数的路径及校验和均记录在 `alignment.yaml`。阶段 A 中记录的 t2、BTC、先验 PCD 和定位 YAML 校验和复核一致。

[标定测量记录](log/navigation_stage_b/calibration.4gNmtB/geometry.json) 与 [地图生成原始日志](log/navigation_stage_b/calibration.4gNmtB/map_regenerate.log) 提供完整统计。

## 3. 离线二维静态地图

首轮地图归档在 [data/go2/nav_map_stage_b_initial](data/go2/nav_map_stage_b_initial)，包含 [map_nav.yaml](data/go2/nav_map_stage_b_initial/map_nav.yaml)、[map_nav.pgm](data/go2/nav_map_stage_b_initial/map_nav.pgm)、[alignment.yaml](data/go2/nav_map_stage_b_initial/alignment.yaml)、原构建参数和地面及占据证据数组。

| 参数 | 数值 |
| --- | --- |
| map_nav 区域 | x = -12～66 m，y = -60～13 m |
| 分辨率 | 0.10 m |
| 原点 / 尺寸 | (-12, -60, 0)，780 × 730 格 |
| 参与的原始映射观测 | 1,988 帧，局部地面拟合均有效 |
| 有一致地面支持的粗网格（0.50 m） | 5,292 个 |
| 未知 / 自由 / 占据格数 | 437,766 / 98,910 / 32,724 |
| PGM 灰度 | 未知 128、自由 254、占据 0 |
| free_thresh / occupied_thresh | 0.25 / 0.65 |

生成工具依据带位姿的原始近场地面观测估计地面，地面高度证据满足多帧支持及相邻区域一致性检查才用于自由空间。完整 PCD 中相对地面 0.18～0.80 m 的几何回波提供静态占据证据，缺少地面或观测支持的区域维持未知。占据证据具有优先级。

使用安装后的 `ros2 run go2_navigation build_nav_map` 再生成地图，PGM、地图 YAML 和地面/占据数组均与首次结果完全一致。

| 文件 | SHA-256 |
| --- | --- |
| map_nav.pgm | `9293c2cf73c238bd8ce655410eb3459c47e025b4010185fbe3f2adada958fe92` |
| map_nav.yaml | `bd19dbea082ee705d6c300a7204db5c3f9632e7cd585b7347827fc9cef4516a0` |

阶段 B 的预览节点按 Foxy 三态阈值解析生成文件，实际发布的 `OccupancyGrid` 尺寸、原点、frame 和全部 569,400 格均与离线结果一致。Foxy 原生 Nav2 map_server 的生命周期及读图验证随阶段 C 接入。

## 4. B1～B4 测试与回放结果

### 4.1 编译和固定输入测试

执行 `colcon build --symlink-install --packages-up-to go2_navigation`，7 个功能包全部编译成功，末次增量构建耗时 59.9 s。已有 FAST-LIO 逻辑继续使用原定位配置，仅增加上述只读状态输出。

| 测试 | 结果 |
| --- | --- |
| B1 已知倾斜 SE(3)、杆臂和平面复合 | 通过，解析例程恢复 (10 m, 5 m, 90°)，满足 1 mm、0.01° 容差 |
| B2 注入全局修正、偏航跨 ±π、速度异常间隔 | 通过；局部差分保持连续，测试偏航速率为 0.20 rad/s |
| B3 倾斜点云、最近回波、自体、地面及空角 | 通过；合法空角为 +inf，合法无障碍扫描亦可发布 |
| B4 水平化、网格索引、PGM 行方向及三态读回 | 通过；地图版本篡改检测及 PCD 字段读取测试通过 |

5 个 C++ 用例和 2 个 Python 用例全部通过。另在本机隔离域 118 执行实际 ROS 合成输入测试，乱序发送同帧全局位姿、点云、重力及外参，得到 14 帧局部里程计与扫描、6 帧不同的全局二维 TF。重复旧全局位姿未刷新全局时效，断流后的局部及扫描时效失效，里程计时间倒退触发会话失效状态。真实 TF 复合最大平移误差为 3.55×10⁻¹⁵ m。

详见 [末次编译日志](log/navigation_stage_b/calibration.4gNmtB/final_build.log)、[测试日志](log/navigation_stage_b/calibration.4gNmtB/tests.log)、[ROS 合成验收](log/navigation_stage_b/calibration.4gNmtB/synthetic/synthetic_result.json)。

### 4.2 t2 全量原始录包回放

Foxy 本机隔离域 117，在名义 1 倍速播放 119.444 s 原始 t2 录包。原 FAST-LIO、BTC、先验地图定位同时运行，新节点与地图预览同步采集。

| 指标 | 阶段 A 基线 | 阶段 B |
| --- | ---: | ---: |
| 原始三话题同帧数 | 1,179 | 1,185 |
| 局部 LIO 新时标频率 | 9.899 Hz | 9.949 Hz |
| BTC 首次正式交接后 STANDBY（从首条局部数据计） | 32.54 s | 32.50 s |
| 原始 /localization 不同测量时标 | 808 | 840 |
| 全局定位新时标频率 | 9.309 Hz | 9.678 Hz |
| 全局定位最大相邻时标间隔 | 1.692 s | 0.890 s |
| 持续地图纠正成功（回放期间） | 29 | 32 |

原三维验收程序返回 `passed=true`，原有两条 TF 边在 840 个同一测量时标完成复合检查。

| 阶段 B 输出 | 不同测量时标数 | 测量频率 |
| --- | ---: | ---: |
| /lio/gravity、/lio/lidar_in_body | 各 1,185 | 9.949 Hz |
| /odom_nav、odom_nav → base_footprint | 各 1,185 | 9.949 Hz |
| /scan、base_footprint → scan_nav | 各 1,185 | 9.949 Hz |
| map_nav → odom_nav | 840 | 9.678 Hz |

各流所有有效输出均找到相应的原始同帧数据。局部输出、扫描和两条局部二维 TF 的时标完全匹配，完整覆盖 `1796891647.807742118` 至 `1796891766.811091184` s。

| 同帧数值检查 | 最大平移误差 | 最大旋转误差 |
| --- | ---: | ---: |
| 局部三维位姿投影与 /odom_nav | 7.11×10⁻¹⁵ m | 3.42×10⁻⁶° |
| 全局投影与两条二维 TF 复合 | 1.67×10⁻¹⁴ m | 3.42×10⁻⁶° |
| 逐帧真实雷达原点投影与 scan_nav TF | 2.67×10⁻¹⁴ m | 0° |
| Foxy tf2 Buffer 同帧 map_nav → base_footprint 查询（840 个） | 3.01×10⁻¹⁴ m | 3.42×10⁻⁶° |
| Foxy tf2 Buffer 同帧 odom_nav → scan_nav 查询（1,185 个） | 7.11×10⁻¹⁵ m | 3.42×10⁻⁶° |

全部 1,185 帧扫描角度与距离元数据符合约定，720 个角度桶使用 0.5° 分辨率。独立用 Python 重算 120 帧实际原始点云的最邻近扫描回波，有限角度桶及空角全部一致，最大距离误差 9.52×10⁻⁷ m。有效障碍角度桶数范围为 155～468，中位数为 385。

### 4.3 地图与扫描在 map_nav 中叠合

来自完整回放的 840 组同时具有全局二维 TF 的扫描位置已转入同一张水平占据图中。303,874 个位于地图区域内的有限扫描端点中，约 89.80% 到最近占据格中心的栅格距离不超过 0.30 m。实时扫描端点也覆盖自由和未知格，保留动态障碍与新观测的证据。

三个位置分散的实际扫描端点在二维图中的索引核对如下。

| map_nav 端点 XY（m） | 网格 (i,j) | PGM 列、行 | OccupancyGrid 值 | 到格中心距离 |
| --- | --- | --- | ---: | ---: |
| (21.247, -38.394) | (332,216) | (332,513) | 100 | 0.0446 m |
| (49.387, -25.249) | (613,347) | (613,382) | 100 | 0.0370 m |
| (32.445, 4.346) | (444,643) | (444,86) | 100 | 0.0060 m |

![实际回放轨迹与同帧 LaserScan 在二维地图中的叠合](log/navigation_stage_b/replay.WtME0n/map_scan_overlay.png)

图中白色表示自由格，黑色表示占据格，灰色表示未知格，蓝色显示已有建图轨迹，红色显示 t2 的水平控制中心轨迹，青色为当前扫描端点。

全部 840 个回放全局控制中心位置在生成地图区域内，其中 786 个位于自由格，54 个与占据候选格冲突。当前地图保留原 PCD 的占据证据。这些冲突需结合真实场地、复测地面和机体外参进行核验。

以指南阶段 C 的 0.50 m 调试半径为参考，按栅格中心至占据/未知格的距离计算，最长连续的回放样本段含 38 个位置，范围约为 (19.55, -36.02) m 至 (21.66, -33.97) m；最大的此类自由连通区约 29.3 m²。该结果可作为后续短距离离线目标选择的区域依据，实际碰撞包络需实测。

### 4.4 时效、校正残差及诊断

采集的诊断快照中，新局部和扫描频率及适配性能如下。

| 指标 | 实测值 |
| --- | ---: |
| 重力冻结后实际滤波器重力方向变化（最大采样值） | 1.478° |
| 完整三维地图纠正的重力残差倾角（最大采样值） | 1.851° |
| 在 5 m 距离、0.40 m 高度代表点的三维/二维纠正 XY 差（最大采样值） | 0.0224 m |
| 每帧扫描转换耗时（诊断快照 P50 / P95 / 最大） | 1.29 / 1.78 / 4.16 ms |
| 逐帧地面相对 odom_nav 原点高度范围 | -0.445～0.234 m |
| 近场拟合地面坡角最大采样值 | 5.48° |

新适配节点实际收到 4,470 条 /localization，抑制重复或历史时标 3,630 条，生成 840 个全局二维 TF。全程无异常扫描、未配对缓存淘汰或倒退局部时标。速度窗口首帧、重新就绪及异常间隔共产生 93 帧未就绪速度，该状态通过诊断显式给出。全局定位建立后的 448 个状态快照中，390 个满足回放输入健康和配对条件。录包停止后局部、全局和扫描均显示过期。

由于参考机体标定尚待实测，整个回放的 `navigation_ready` 始终为 false，符合本阶段离线验证约定。合成测试额外验证了全局旧时标反复发布、输入断流和局部时间倒退的失效响应。

完整原始数据见 [阶段 B 回放验收](log/navigation_stage_b/replay.WtME0n/report.json)、[阶段 A 链路回归](log/navigation_stage_b/replay.WtME0n/handoff.json)、[时效及投影分析](log/navigation_stage_b/replay.WtME0n/analysis.json)、[诊断快照](log/navigation_stage_b/replay.WtME0n/adapter_status.json)。

## 5. 复现入口

以下操作从工作区根目录运行。

```bash
cd /home/rex/project/unitree_go2
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-up-to go2_navigation
source install/setup.bash
colcon test --packages-select go2_navigation
```

按原建图数据生成地图。

```bash
ros2 run go2_navigation build_nav_map \
  --mapping-bag /home/rex/data/go2/map.db3 \
  --mapping-odom /home/rex/data/go2/lio_map/lio_map_0.db3 \
  --observations /home/rex/data/go2/btc_input/map
```

已有的 `1-prior_relocalization.sh`、`2-lio_relocalization.sh` 和 `3-btc_relocalization.sh` 就绪后，在相同 ROS 测试域启动适配节点和可选地图预览，再按原 `5-play_relocalization.sh` 回放。

```bash
export ROS_DOMAIN_ID=117
source scripts/relocalization_env.bash
ros2 launch go2_navigation nav_adapter.launch.py preview_map:=true
```

也可使用完整验收入口自动启动上述节点，保存观测结果，并在结束后清理本次进程。

```bash
export ROS_DOMAIN_ID=117
source scripts/relocalization_env.bash
mkdir -p log/navigation_stage_b
replay_dir=$(mktemp -d "$PWD/log/navigation_stage_b/replay.XXXXXX")
python3 -u src/go2_navigation/test/check_stage_b_replay.py --output-dir "$replay_dir"
MPLCONFIGDIR="$replay_dir/mpl" python3 src/go2_navigation/test/analyze_stage_b_replay.py "$replay_dir"
```

合成 ROS 测试可在独立本机 ROS 域 118 运行。

```bash
export ROS_DOMAIN_ID=118
source scripts/relocalization_env.bash
python3 src/go2_navigation/test/check_adapter_synthetic.py "$PWD/log/navigation_stage_b/synthetic"
```

阶段 B 回放结束时，第一次采集统一向进程组发送 SIGINT 曾使地图预览收到重复退出信号。验收脚本已改为由 launch 转发退出信号，随后在合成回归中验证了适配节点和预览节点均正常退出。本次两次测试的进程均已清理。

## 6. 后续阶段的输入与约束

- 阶段 C 可直接使用本次生成的 map_nav 地图、适配 YAML 及 /odom_nav、/scan、二维 TF，接入 Foxy 导航节点和统一录包时钟。在已核实的自由连通区域内选择首轮离线规划目标。
- 先验图中与实际回放控制中心冲突的占据候选需要进一步核验。机体外参及碰撞包络、扫描高度和自体过滤仍使用参考值，实机启用前应完成标定。
- 现有 MID360 预处理字段和逐点时标问题、持续定位内部匹配健康信息及定位重置恢复按指南纳入阶段 D，当前适配诊断已经提供新时标、缓存配对和基本时效失效依据。

**B1、B2、B3 和 B4 的离线验收通过，阶段 B 的导航输入和地图资产已经交付。**

## 7. 自动覆盖与多帧去噪复验

默认用全部 3,100 帧配准建图位姿及其观测半径确定范围，边界对齐至 0.50 m 地面网格。仍可用 `[xmin, ymin, xmax, ymax]` 指定单独的地图区域。自由空间基于可信地面和观测支持，缺证据区域保留未知。当前地图和参数分别见 [map_nav.yaml](data/go2/nav_map/map_nav.yaml) 与 [map_build.yaml](src/go2_navigation/config/map_build.yaml)。

原 PCD 提供相对地面 0.18～0.80 m 的占据候选。候选格至少需要 3 个不同建图帧支持，首末支持的测量时刻至少相隔 0.35 s。同一帧在每格只计一次，匹配允许栅格边缘外 0.06 m 的水平偏差，以及候选高度范围外 0.10 m 的垂直偏差。未确认的候选格只有具备直接多帧地面证据才可判为自由。实际 66,997 个候选格中，34,810 个通过确认。每格的观测数及时间跨度与地面证据一起保存在 [map_evidence.npz](data/go2/nav_map/map_evidence.npz)。

| 指标 | 首轮地图 | 优化后 |
| --- | ---: | ---: |
| XY 范围（m） | x −12～66，y −60～13 | x −81.5～65，y −61～14 |
| 栅格宽 × 高（0.10 m/格） | 780 × 730 | 1,465 × 750 |
| 自由面积（m²） | 989.10 | 2,240.24 |
| 已知面积（m²） | 1,316.34 | 2,588.34 |
| 同一组 `t2` 轨迹的自由 / 占据 / 未知样本 | 786 / 54 / 0 | 834 / 0 / 6 |
| 距该轨迹样本 1 m 内的占据格 | 1,346 | 156 |
| 两图重叠区内至少 10 帧复现的扫描端点，距占据格中心不超过 0.30 m 的比例 | 96.40% | 96.81% |

新版在首轮范围外增加 1,243.55 m² 已知区域。两图使用同一份 `t2` 采集结果比较，共用 840 个轨迹样本及 303,750 个扫描端点。约 `(52.6, -28.8)` m 的 6 个轨迹样本因粗地面格未通过一致性检查而保持未知。全体扫描端点中，距占据格中心 0.30 m 内的比例由 89.84% 变为 86.09%。 [前后对比数据](log/navigation_stage_b/map_update.dbyOrg/comparison.json)

![初版与新版地图覆盖和道路局部对比](log/navigation_stage_b/map_update.dbyOrg/map_comparison.png)

在 Foxy 下重新编译了 `go2_navigation`，5 个 C++ 用例和 4 个 Python 用例全部通过。按第 5 节的生成入口重建两次，PGM、YAML 和标定清单的 SHA-256 相同，7 个证据数组逐项一致。 [编译日志](log/navigation_stage_b/map_update.dbyOrg/colcon_build.log) · [测试日志](log/navigation_stage_b/map_update.dbyOrg/colcon_test.log) · [重建校验和](log/navigation_stage_b/map_update.dbyOrg/regenerated.sha256)

最终版本在独立本机 ROS 域 120 完整回放 `t2.db3`，原定位交接和阶段 B 数据检查均通过。采集 1,188 组同帧局部数据和 1,142 组不同测量时标的全局二维 TF。实际 `/map` 的坐标系、原点、分辨率与文件一致，1,098,750 个栅格逐格相同。三个分布在场地内的扫描端点通过地图索引检查。 [回放验收](log/navigation_stage_b/map_update.dbyOrg/replay/report.json) · [地图和 TF 分析](log/navigation_stage_b/map_update.dbyOrg/replay/analysis.json)

将最终回放的同一组 1,142 个控制中心样本分别投到两版地图，落入占据格的样本从 70 个降至 1 个。新版有 1,084 个自由样本及 57 个未知样本。未知样本对应未通过一致性检查的粗地面格，剩余占据样本的栅格获得 5 帧支持，首末相隔约 0.40 s。 [最终回放路径对比](log/navigation_stage_b/map_update.dbyOrg/replay/final_map_path_comparison.json)

## 8. 离线地图编辑器

从工作区根目录启动，默认加载阶段 B 的 [alignment.yaml](data/go2/nav_map/alignment.yaml)。

```bash
source install/setup.bash
ros2 run go2_navigation edit_nav_map
```

界面使用英文和系统默认字体。选择 `Free`、`Occupied` 或 `Unknown` 后可直接用 `Brush` 涂改。在 `Polygon Selection` 模式下点击各顶点，按 Enter 或 `Apply Selection` 填充。滚轮缩放，中键平移。Ctrl+Z 撤销，Ctrl+Shift+Z 重做。在同一视角切换 `Original` 和 `Edited`，可分别叠加建图轨迹、地面观测和改动高亮。

`Save Patch` 生成 JSON，可用 `Import Patch` 导入，也可通过 `--patch` 启动时加载。`--alignment` 可选用另一张底图。补丁按地图坐标定位，并核对三维先验图、标定变换、分辨率和各格原值。相同网格对齐下可以在重新裁切的图上复用，遇到冲突或越界时整份补丁会被拒绝。

`Export Map` 创建新目录，写入三态 PGM、地图 YAML、标定清单及补丁，并复制原始观测证据。新清单记录地图、补丁和证据的校验和，保留原地图的地面标定及三维先验引用。

使用阶段 B 的 1,465 × 750 栅格和 3,100 个建图轨迹样本进行了离屏 Qt 交互验证。三态画笔和多边形测试共编辑 168 格，撤销、重做、前后预览、补丁重放及导出回读通过。原图的 PGM、YAML、标定清单和证据文件的 SHA-256 核对一致。 [验证结果](log/navigation_stage_b/editor.ZCNrO3/validation.json) · [测试导出](log/navigation_stage_b/editor.ZCNrO3/validation_map/map_nav.yaml)

英文版在仅启用 DejaVu 字体的 Qt 离屏环境中再次通过地图编辑和导出回读验证。 [英文界面](log/navigation_stage_b/editor_en.JNkFGD/editor.png) · [复验结果](log/navigation_stage_b/editor_en.JNkFGD/validation.json)
