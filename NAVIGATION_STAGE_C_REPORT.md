# 导航移植阶段 C 实现与验收

依据移植指南第 6、9、10 节，使用阶段 B 多帧去噪后的二维地图接入 ROS 2 Foxy 的 Nav2 0.4.7。继续使用 BTC、FAST-LIO 和先验地图定位提供位姿。[导航移植指南](NAVIGATION_PORTING_GUIDE.md) · [阶段 B 验收](NAVIGATION_STAGE_B_REPORT.md#7-自动覆盖与多帧去噪复验)

## 启动与配置

| 项目 | 配置 |
| --- | --- |
| 地图 | Nav2 map_server 读入经 `alignment.yaml` 校验的 `map_nav.yaml`，用 transient-local QoS 发布 `/map` |
| 坐标 | `map_nav → odom_nav → base_footprint → scan_nav`，由阶段 B 适配节点发布 |
| 全局规划 | NavFn Dijkstra，静态图、实时障碍和膨胀层，禁止穿过未知格 |
| 局部控制 | DWB，滚动窗口为 4 × 4 m，分辨率 0.05 m，共用 0.50 m 调试碰撞半径 |
| 障碍 | 默认只标记有限回波，两个代价地图均关闭射线清除及机器人轮廓清除 |
| 速度 | `/cmd_vel_nav`，纵向 −0.15～0.20 m/s，横向 ±0.10 m/s，平动合速不超过 0.20 m/s，偏航 ±0.40 rad/s |
| 行为树 | 1 Hz 重规划与跟踪，异常时由入口管理暂停 |

回放器按 bag 的 storage timestamp 发送原始 CDR，保留 LiDAR 和 IMU 的采集头及点内时标。它用单调时钟以 100 Hz 推进 `/clock`，暂停及 EOF 时冻结。重新播放从新的 launch 会话开始。回放入口把 FAST-LIO 的 IMU、PointCloud2 接收队列设为 200、20，以容纳并行运行 Nav2 时的处理抖动。地图在首个有效时钟到来后激活，若首次地图时标偏离录包时间则重新配置地图服务器。导航服务器在地图和适配状态就绪后激活。看门狗用单调时钟检测断流，并在回放时对照 `/clock` 检查积压的测量。

Foxy 原版导航入口通过 `RewrittenYaml` 选择行为树文件。参数模板显式声明 `default_bt_xml_filename`，行为树的两个 action 节点显式设置 200 ms 响应超时。回放验证用有 ROS 时间戳的 `/local_costmap/costmap_raw` 与同帧 TF 对齐扫描。 [Foxy 导航 launch](https://raw.githubusercontent.com/ros-navigation/navigation2/0.4.7/nav2_bringup/bringup/launch/navigation_launch.py) · [Foxy 行为树 action 实现](https://raw.githubusercontent.com/ros-navigation/navigation2/0.4.7/nav2_behavior_tree/include/nav2_behavior_tree/bt_action_node.hpp) · [Foxy 代价地图发布实现](https://raw.githubusercontent.com/ros-navigation/navigation2/0.4.7/nav2_costmap_2d/src/costmap_2d_publisher.cpp)

本机依赖解包到工作区 `install/nav2_foxy`，通过 `scripts/navigation_env.bash` 加载，保留 `/opt/ros/foxy` 的原环境。机体外参仍采用阶段 B 的参考值。回放使用 `ready_for_replay`，实时入口要求 `navigation_ready`。真实运动输出与闭环到达属于后续阶段。

## 编译与回放验收

- `colcon build --symlink-install --packages-up-to go2_navigation` 完成 7 个包。导航包的几何、地图读写和编辑器测试共 15 条结果，零失败。此次修改的 Python 文件经 `ty` 检查通过。 [编译日志](log/navigation_stage_c/build_final.log) · [测试统计](log/navigation_stage_c/test_result.log) · [ty 日志](log/navigation_stage_c/ty.log)
- C1 的 1 倍速回放覆盖全部 119.445 s，发布 1,195 帧 LiDAR 和 23,876 条 IMU。15 个节点统一使用录包时钟，地图服务器与 5 个导航服务器进入 active。启动暂停和 EOF 时钟冻结均已验证，首条 LiDAR 和 IMU 的 CDR 样本与录包逐字节一致。实际 `/map` 在 `map_nav` 下，全部 1,098,750 个栅格与阶段 B 文件一致。 [1 倍速回放结果](log/navigation_stage_c/replay.rzup69tl/report.json)
- C2 在 `map_nav` 的 (13.986, −48.250) m 处下达短目标，NavFn 产出 27 个路径点。以不超过 0.05 m 的间距检查路径，采样点均位于静态图的已知自由格。采集到 84 张与扫描对齐的局部代价地图，最佳样本的 211 个落点均在致命格的 0.15 m 范围内。首条有效 DWB 速度为 (−0.150, 0.075, −0.327)，单位分别为 m/s、m/s、rad/s。全部速度通过限幅检查。 [路径、代价地图和速度数据](log/navigation_stage_c/replay.rzup69tl/navigation_data.npz) · [路径坐标](log/navigation_stage_c/replay.rzup69tl/plan_xy.npy)
- C3 中，距机器人 0.75 m 的受控障碍被标为致命单元，DWB 前进速度从 0.200 降至 0.073 m/s。移除障碍后标记仍保留，额外输入沿原束方向的已知自由有限射线后才清除。该射线源只在验证配置中启用。 [受控结果](log/navigation_stage_c/final_smoke.q6rwtvan/obstacle/report.json)
- 机器人轮廓覆盖的静态未知格保持未知，839,916 个静态未知格中转为自由的数量为 0。停止扫描约 0.40 s 后入口撤销就绪并暂停控制器。恢复扫描可重新就绪，随后让测量相对 `/clock` 落后 0.8 s，依然触发撤销就绪。 [受控日志](log/navigation_stage_c/final_smoke.q6rwtvan/obstacle/check.log)

1 倍速下，里程计和扫描相对录包时钟的延迟第 95 百分位分别为 1.46 s 和 1.55 s。就绪过后的诊断样本记录到约 8.4 s 的连续未就绪段。所有适配就绪诊断中的测量都符合既定时效阈值，全程未触发定位会话重置。实际规划和速度验收发生在健康时段，积压期间入口按时效检查暂停。 [适配节点诊断](log/navigation_stage_c/replay.rzup69tl/adapter_status.json)

取得路径与非零速度后撤销测试目标。图中的路径和局部代价地图取自各自的记录时刻，扫描使用该帧 TF 叠合。录包位姿按原始轨迹推进。

![NavFn 路径、扫描与局部代价地图叠合以及 DWB 调试速度](log/navigation_stage_c/replay.rzup69tl/navigation_validation.png)

0.75 倍速对照回放也覆盖全包，生成 25 点路径和 107 张与扫描对齐的局部代价地图。扫描延迟中位数从 0.216 s 降至 0.085 s，适配就绪诊断占比从 255/565 升至 406/725。扫描延迟第 95 百分位仍为 1.51 s，最长连续未就绪段约 5.5 s，按录包时钟计。默认回放速度为 1 倍。 [0.75 倍速结果](log/navigation_stage_c/replay_075.fmlvo6jp/report.json)

RViz 在暂停回放中启动，收到 1465 × 750 栅格并创建地图显示对象，同时发布了降采样先验点云。本机 WSL 的 OpenGL 地图着色器仍报链接错误。正式 C1～C3 验收由无界面脚本采集。 [RViz 启动日志](log/navigation_stage_c/rviz_software.gla_woiv/launch.log)

## 复现

从仓库根目录执行。每次验证使用一个空闲的本机 ROS 域。

```bash
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-up-to go2_navigation
source scripts/navigation_env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=137

python3 src/go2_navigation/test/check_stage_c_replay.py \
  --output-dir log/navigation_stage_c/replay_check

python3 src/go2_navigation/test/check_stage_c_obstacle.py \
  --output-dir log/navigation_stage_c/obstacle_check
```

交互回放可由以下命令启动。启用 RViz 后，在定位和导航就绪时于 `map_nav` 的已知自由区域发送 Nav2 Goal。默认启动后直接播放，`start_paused:=true` 可在首帧暂停，然后通过 `/replay_with_clock/pause` 的 `std_srvs/srv/SetBool` 服务继续。

```bash
ros2 launch go2_navigation navigation_replay.launch.py rviz:=true
```

## 手动地图补丁复验

使用地图编辑器的补丁校验和导出逻辑，将用户的补丁导出到 `data/go2/nav_map_patched`。回读逐格确认 2,505 个补丁片段完整应用，修改范围与 JSON 一致。独立清单记录了图像、地图 YAML、补丁和观测证据的校验和。复验脚本用 `--alignment` 显式选用新清单。 [输入补丁](data/go2/nav_map/nav_map_patch.json) · [修补版清单](data/go2/nav_map_patched/alignment.yaml) · [导出校验](log/navigation_stage_c/patched_map.XQTFeUkO/map_export.json)

| 栅格状态 | 原图 | 修补图 |
| --- | ---: | ---: |
| 未知 | 839,916 | 820,594 |
| 自由 | 224,024 | 243,619 |
| 占据 | 34,810 | 34,537 |

共 19,595 格改为自由，其中 19,322 格原为未知，273 格原为占据。修补图为 1465 × 750，分辨率为 0.10 m。

- 重新编译 7 个包通过，导航包 15 项测试零失败。 [编译日志](log/navigation_stage_c/patched_map.XQTFeUkO/build.log) · [测试统计](log/navigation_stage_c/patched_map.XQTFeUkO/test_result.log)
- C1 的 1 倍速 `t2` 回放覆盖全部 119.445 s，发布 1,195 帧 LiDAR、23,876 条 IMU。15 个节点使用录包时钟，6 个生命周期节点进入 active，EOF 时钟冻结。实际 `/map` 与修补版 PGM 逐格相同。 [全量回放结果](log/navigation_stage_c/patched_map.XQTFeUkO/replay/report.json)
- C2 的实际回放短目标为 (4.972, −47.583) m。25 点 NavFn 路径长 1.31 m，沿路径以 0.05 m 的最大间隔取样，51 个样本覆盖 14 个原未知、修补后为自由的栅格。126 张局部代价地图与扫描对齐，最佳样本为 183/183 个落点。首条有效 DWB 速度为 (0.168, −0.050, 0.182)，单位为 m/s、m/s、rad/s。全部速度通过限幅检查。 [路径坐标](log/navigation_stage_c/patched_map.XQTFeUkO/replay/plan_xy.npy) · [代价地图和速度数据](log/navigation_stage_c/patched_map.XQTFeUkO/replay/navigation_data.npz)
- 修补图的 C3 受控验证通过。障碍标记后，DWB 前进速度从 0.200 降至 0.073 m/s。仅在提供已核实的有限自由射线后清除标记。扫描中断约 0.40 s 后撤销就绪并暂停控制器，相对录包时钟迟到的测量同样被拦截。820,594 个剩余静态未知格中转为自由的数量为 0。 [受控复验](log/navigation_stage_c/patched_map.XQTFeUkO/obstacle/report.json)

另用相同起点 (−21.85, −48.45) m 和目标 (−18.85, −48.45) m 对比 NavFn 的规划。原图的绕行路径为 3.42 m，修补图经 10 个新自由格规划出 3.07 m 的路径，缩短约 10.3%。 [原图规划](log/navigation_stage_c/patched_map.XQTFeUkO/route_original/report.json) · [修补图规划](log/navigation_stage_c/patched_map.XQTFeUkO/route_patched/report.json)

![同一起终点在原图与修补图上的 NavFn 路径](log/navigation_stage_c/patched_map.XQTFeUkO/patch_route_comparison.png)

本轮 1 倍速回放的扫描延迟 P95 为 1.08 s，诊断样本记录的最长连续未就绪段约 1.8 s。入口在积压期间按时效检查暂停，全程未触发定位会话重置。 [适配节点诊断](log/navigation_stage_c/patched_map.XQTFeUkO/replay/adapter_status.json)

在同一 Foxy 环境中重跑完整回放及受控验证。

```bash
source scripts/navigation_env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=150

python3 src/go2_navigation/test/check_stage_c_replay.py \
  --alignment data/go2/nav_map_patched/alignment.yaml \
  --output-dir log/navigation_stage_c/patched_replay_check

python3 src/go2_navigation/test/check_stage_c_obstacle.py \
  --alignment data/go2/nav_map_patched/alignment.yaml \
  --output-dir log/navigation_stage_c/patched_obstacle_check
```
