# 导航移植阶段 A 验收报告

日期为 2026-12-23，依据 [NAVIGATION_PORTING_GUIDE.md](NAVIGATION_PORTING_GUIDE.md) 第 9 节阶段 A 和第 10.2 节 A1。

**A1 验收通过。** 已在本机 Foxy 环境编译并完整回放 `t2.db3`，验证 FAST-LIO 局部里程计、BTC 自动重定位交接、先验地图持续定位和原始三维 TF。现有 BTC 验收程序返回 `passed=true`，同一时标的点云在先验地图中有良好的三维叠合。

本次沿用提交 `4cfca7f1c0a2c43cd98aecf2fb0b6665a15e58ff` 的定位源码、启动入口和 YAML 参数。数据与参数文件的 SHA-256 在回放前后核对一致。

## 1. 环境和数据

| 项目 | 本次实际设置 |
| --- | --- |
| 系统 | Ubuntu 20.04.6 LTS / ROS 2 Foxy / WSL2 |
| ROS 域 | `ROS_DOMAIN_ID=117`、`ROS_LOCALHOST_ONLY=1` |
| 线程与时钟 | `OMP_NUM_THREADS=2`，原有墙钟运行方式，录包保留历史消息时标 |
| 构建 | Release，`colcon build --symlink-install`，5 个依赖包全部成功，耗时 31.7 s |
| 回放输入 | `data/go2/t2.db3`，603.6 MiB，119.444 s，正常 1 倍速 |
| 原始传感器消息 | 1,195 帧 `/livox/lidar`（PointCloud2），23,876 条 `/livox/imu` |
| 先验图 | `src/FAST_LIO/PCD/map.pcd`，3,652,174 点 |
| BTC 数据库 | `data/go2/btc_db.bin`，3,100 个关键帧 |
| FAST-LIO 参数 | `src/FAST_LIO/config/mid360_localization.yaml` |
| BTC 参数 | `src/btc_desc/config/relocalization_t1.yaml`、`config_outdoor.yaml` |
| 持续定位参数 | `src/prior_map_localization/config/localization.yaml` |

主要输入校验和如下。

| 文件 | SHA-256 |
| --- | --- |
| t2.db3 | `41b88a8aa8997197fdba4fdeca1ba02edfa9d9d09e03bc2e551f7520dc5ac147` |
| btc_db.bin | `c320a42dce5ce920cd1b8384b76198d35e4ed5f2a834ea64906f40f7216086bd` |
| map.pcd | `8b50b6ac55b61a7462702d20fcfe05ba2846f04315f73e18e2d8aab17802f762` |

所有数据、配置、构建与录包信息见 [input.sha256](log/navigation_stage_a/t2.Y5XIO4/input.sha256)、[build.log](log/navigation_stage_a/t2.Y5XIO4/build.log) 和 [bag_info.txt](log/navigation_stage_a/t2.Y5XIO4/bag_info.txt)。

## 2. 回放结果及 BTC 交接

进行了两轮原样回放。第一轮观测进程在回放期间被执行会话终止（退出码 143），定位节点日志仍记录到录包末帧。清理第一轮启动的进程后，第二轮采用独立的观测进程完整采集。正式验收采用第二轮数据，播放器正常退出（退出码 0），含末尾 3 s 观测共历时 123.13 s。

| BTC 状态和时序 | 第一轮（日志） | 第二轮（完整验收） |
| --- | ---: | ---: |
| 初次同步至发送初始位姿 | 3.71 s | 32.16 s |
| 初次同步至 `STANDBY` | 4.09 s | 32.52 s |
| 一致性验证窗口超时 | 0 次 | 2 次 |
| `/initialpose` 正式交接 | 1 次 | 1 次 |

第二轮从观测到首条 FAST-LIO 数据开始，1.047 s 获得第一次 BTC 候选，32.184 s 收到 `/initialpose`，32.542 s 观察到 `STANDBY`。正式初值与同一纳秒时标的 `verified_pose` 一致，持续定位成功建立 `T_map_camera_init` 并加载先验图。STANDBY 后 BTC 与 ICP 计算计数保持稳定。

| 第二轮 BTC / FRICP 实测指标 | 数值 |
| --- | ---: |
| 同步帧 / BTC 查询 / 命中 | 320 / 302 / 42 |
| ICP 任务 / 通过单次校验 | 14 / 14 |
| BTC 查询耗时 P50 / P90 | 5.94 / 8.92 ms |
| ICP 任务耗时 P50 / P90 | 753.05 / 827.37 ms |
| 14 次 ICP fitness 范围 | 0.9732～0.9976 |
| 14 次 ICP 内点 RMSE 范围 | 0.1217～0.1282 m |
| 正式交接帧 fitness / RMSE | 0.9956 / 0.1221 m |
| 正式交接时标 | `1796891678.508530378` s |

当前 BTC 启动配置为 `dry_run=false`、方法 5、三次一致性验证，接受条件为 fitness ≥ 0.80、RMSE ≤ 0.25 m，一致性窗口为 5 s。两轮均成功交接，日志显示本机这一参数组合的初定位等待时间存在波动。

详见 [第二轮 BTC 日志](log/navigation_stage_a/t2.Y5XIO4/btc.log)、[既有验收程序输出](log/navigation_stage_a/t2.Y5XIO4/handoff.json) 及 [第一轮 BTC 日志](log/navigation_stage_a/t2.HBmMbh/btc.log)。

## 3. 话题频率、测量时标和 TF

频率按不同 header.stamp 的数量和首末测量时标计算。接收频率以观测进程的实际接收时间单独计算。

| 话题或 TF 边 | 接收消息数 | 不同测量时标数 | 测量频率 | 最大相邻时标间隔 |
| --- | ---: | ---: | ---: | ---: |
| `/Odometry`，camera_init → body | 1,179 | 1,179 | 9.899 Hz | 0.274 s |
| `/cloud_registered_body`，body | 1,179 | 1,179 | 9.899 Hz | 0.274 s |
| `/cloud_registered`，camera_init | 1,179 | 1,179 | 9.899 Hz | 0.274 s |
| TF camera_init → body | 1,179 | 1,179 | 9.899 Hz | 0.274 s |
| `/localization`，map → body | 4,480 | 808 | 9.309 Hz | 1.692 s |
| TF map → camera_init | 808 | 808 | 9.309 Hz | 1.692 s |

- 三个 FAST-LIO 输出的 1,179 个时标逐个精确匹配，覆盖 `1796891647.807742118` 至 `1796891766.811091184` s。各话题及两条动态 TF 边均无观测到的时标倒退。
- `/localization` 的有效测量时标范围为 `1796891680.121029138` 至 `1796891766.811091184` s。808 个时标均有三个 FAST-LIO 输入及两条原始 TF 边。最后一个测量时标与局部里程计末帧相同。
- 按全局定位首末时标范围统计，同期共有 858 条局部里程计，观测到全局定位输出对应其中 808 条，50 条局部时标没有对应全局输出。
- `/localization` 接收频率约 49.93 Hz，实际新时标接收频率约 9.32 Hz，共有 3,672 条重复时标消息。相同测量时标的位姿无冲突。
- `/cloud_registered` 的单帧点数中位值为 4,831，`/cloud_registered_body` 为 17,469。`/Odometry` 与 `/localization` 的 twist 在本次观测中均为零。

同一时标的 TF 复合检查结果如下，使用现有验收程序的 1 mm、0.01° 容差。在 Foxy 的 tf2 Buffer 中重新装载实测变换后，808 个全局时标的 `lookup_transform("map", "body", t)` 全部成功。

| 检查 | 比对样本 | 最大平移误差 | 最大旋转误差 |
| --- | ---: | ---: | ---: |
| camera_init → body 与 `/Odometry` | 1,179 | 0 m | 3.82×10⁻⁶° |
| map → camera_init → body 与 `/localization` | 808 | 1.56×10⁻¹¹ m | 2.96×10⁻⁶° |
| tf2 Buffer 精确时标查询与 `/localization` | 808 | 1.56×10⁻¹¹ m | 3.42×10⁻⁶° |

TF 缺样、位姿冲突和非法位姿计数均为零。

详见 [capture.json](log/navigation_stage_a/t2.Y5XIO4/capture.json)、[timestamps.csv](log/navigation_stage_a/t2.Y5XIO4/timestamps.csv)、[poses.json](log/navigation_stage_a/t2.Y5XIO4/poses.json) 和 [tf_lookup.json](log/navigation_stage_a/t2.Y5XIO4/tf_lookup.json)。

## 4. 持续配准及地图叠合

第二轮采集期间持续定位记录了 **29 次全局纠正成功**，停止节点时又完成 1 次正在处理的计算。按 [global_localization.cpp](src/prior_map_localization/src/global_localization.cpp) 的接受逻辑，成功纠正满足内部 fine fitness > 0.95、inlier RMSE < 0.25 m。当前日志公开成功时标，逐次内部评分和失败次数暂无直接输出。

匹配成功日志中的扫描时标与实际收到的 `/cloud_registered`（考虑日志浮点时标舍入）可计算端到端耗时，包括调度等待、配准和处理延迟。

| 持续纠正指标（含末次计算） | 中位值 | 最大值 |
| --- | ---: | ---: |
| 同帧扫描接收至纠正成功日志 | 2.676 s | 7.851 s |
| 相邻成功纠正的实际时间间隔 | 2.576 s | 7.755 s |
| TF 纠正对同帧 IMU 位姿的平移影响 | 0.110 m | 0.272 m |
| TF 纠正对同帧 IMU 位姿的旋转影响 | 1.270° | 2.870° |

最后两项根据 28 次观测到的 `map → camera_init` 变化计算，固定当前局部 IMU 位姿，比较使用纠正前后 TF 得到的全局位姿。持续纠正内部的单次纯计算耗时尚无独立日志。

### 4.1 三维最近邻检验

在正式交接后，从测量时标跨度约 33.2～117.2 s 的数据按约 1 s 间隔选取 82 组同帧的 `/cloud_registered`、`/cloud_registered_body` 及完整原始 TF。将两类点云分别经 `T_map_camera_init(t)` 和 `T_map_body(t)` 转入原始 map 坐标系，使用现有 `fast_robust_icp::KdTreeIndex` 在完整 PCD 中查询三维最近邻。

| 点云 | 抽样帧数 | 有效点数 | 距离 ≤ 0.30 m | 距离 ≤ 0.50 m | 0.30 m 内点 RMSE |
| --- | ---: | ---: | ---: | ---: | ---: |
| `/cloud_registered` | 82 | 346,407 | 98.09% | 99.44% | 0.1171 m |
| `/cloud_registered_body` | 82 | 1,357,145 | 99.27% | 99.77% | 0.1086 m |

`/cloud_registered` 单帧 0.30 m 内点率最低为 94.65%，`/cloud_registered_body` 最低为 96.73%。此处统计直接使用原始 PCD 最近邻距离。持续定位内部的 fine 评分使用其裁剪、体素降采样后的配准子图。

### 4.2 点云叠合图

RViz 与 `prior_map_display` 按原有入口启动，后者在 map 坐标系中发布 572,675 个显示用点。WSLg 窗口截取结果为全黑，以下图由完整回放中实际采集的位姿、TF 和点云重建，灰色为三维先验图的 XY 投影，青色为对应时标的扫描，红色为全局定位轨迹或 IMU 位置。图中的距离指标使用完整 XYZ 计算，显示坐标采用原始 map 系。

![t2 回放全局轨迹与三个同帧点云叠合样本](log/navigation_stage_a/t2.Y5XIO4/map_overlay.png)

详见 [地图叠合统计](log/navigation_stage_a/t2.Y5XIO4/map_overlap.csv)、[配准耗时记录](log/navigation_stage_a/t2.Y5XIO4/corrections.csv)、[分析结果](log/navigation_stage_a/t2.Y5XIO4/analysis.json) 和 [持续定位日志](log/navigation_stage_a/t2.Y5XIO4/prior.log)。

## 5. 后续阶段需要使用的基线

1. BTC 确认全局定位的实际时间可从约 4 s 增加至约 33 s，阶段 B、C 的入口应以有效定位和对应 TF 的实际就绪状态为依据。
2. 局部里程计输出接近 10 Hz，全局定位存在重复时标及部分局部帧未对应全局输出的情况。第二轮出现 6 段超过 0.30 s 的全局新测量间隔，其中最长为 1.692 s。阶段 B 的配对缓存及阶段 D 的状态判断需覆盖这些情况。
3. 全局地图纠正可对同一时刻的 IMU 全局位置产生约 0.27 m 的变化。阶段 B 应按移植指南使用连续局部位姿生成导航里程计和速度，将地图校正应用于导航的全局变换。
4. FAST-LIO 未填充实测 twist。阶段 B 的首版速度反馈按局部平面位姿差分方案实现。
5. 本轮 FAST-LIO 记录 1,183 次 `Failed to find match for field 'reflectivity'`。t2 的原始 PointCloud2 实际包含 `intensity`（FLOAT32）与 `timestamp`（FLOAT64）。当前 MID360 预处理按 `reflectivity` 字段解析并使用已有的扫描时标估计逻辑。后续按指南引用的[断流和 MID360 逐点时标修复方案](src/btc_desc/docs/FAST-LIO断流恢复与MID360逐点时标修复方案.md)核对。该警告对本次初定位和持续配准的实际影响尚待单独分析。

本次回放结束后，测试域内启动的所有节点均已退出。FAST-LIO 在统一发送 SIGINT 后由 launch 记录退出码 -2，观测期间各定位节点一直正常运行。故障录包 `t1.db3` 的回归验证按指南列入阶段 D。

## 6. 复现方法和原始证据

工作区已有启动入口即可复现，本次实际构建命令为

```bash
cd /home/rex/project/unitree_go2
source /opt/ros/foxy/setup.bash
colcon --log-base log/navigation_stage_a/t2.HBmMbh/build build \
  --symlink-install --packages-up-to fast_lio btc_desc prior_map_localization \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

分别打开终端，设置同一个本机 ROS 测试域并在工作区根目录运行；前三个节点进入就绪状态后再播放录包。

```bash
export ROS_DOMAIN_ID=117
bash ./1-prior_relocalization.sh
bash ./2-lio_relocalization.sh
bash ./3-btc_relocalization.sh
bash ./4-rviz_relocalization.sh
bash ./5-play_relocalization.sh
```

第二轮自动采集使用 [capture.py](log/navigation_stage_a/t2.Y5XIO4/capture.py)，它复用仓库的 [check_relocalization.py](src/btc_desc/test/check_relocalization.py)，补充三话题同帧匹配、频率统计、位姿记录和抽样扫描。复测时将采集工具复制到新的日志目录，便于保留本次基线。

```bash
cd /home/rex/project/unitree_go2
run_dir=$(mktemp -d "$PWD/log/navigation_stage_a/t2.XXXXXX")
cp log/navigation_stage_a/t2.Y5XIO4/{capture.py,analyze.py,map_distances.cpp} "$run_dir/"
source scripts/relocalization_env.bash
export ROS_DOMAIN_ID=117 ROS_LOG_DIR="$run_dir/ros" TMPDIR="$run_dir/tmp"
mkdir -p "$ROS_LOG_DIR" "$TMPDIR"
python3 -u "$run_dir/capture.py"
```

生成三维距离统计和叠合图的计算入口如下。它复用本仓库的 KD-tree 实现。

```bash
g++ -O2 -std=c++17 -I/usr/include/pcl-1.10 -I/usr/include/eigen3 \
  -Isrc/fast_robust_icp/include "$run_dir/map_distances.cpp" \
  src/fast_robust_icp/src/kdtree_index.cpp -lpcl_io -lpcl_common \
  -o "$run_dir/map_distances"
export MPLCONFIGDIR="$run_dir/mpl"
mkdir -p "$MPLCONFIGDIR"
python3 -u "$run_dir/analyze.py"
```

完整验收证据保存在 `log/navigation_stage_a/t2.Y5XIO4/`，第一次运行日志保存在 `log/navigation_stage_a/t2.HBmMbh/`，包括原始 ROS 日志、消息时标、位姿、抽样点云和分析程序。上述日志目录由仓库的 gitignore 管理，本文保留测得的验收结果供后续阶段比较。

**阶段 A 结论为通过，可进入阶段 B 的坐标适配、障碍物扫描和离线地图移植。**
