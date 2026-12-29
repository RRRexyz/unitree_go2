# 阶段 D 验收记录

阶段 D 使用现有 ROS 2 Foxy 和工作区 Nav2 0.4.7。回放加载阶段 C 复验用的修补图。MapServer 的 `/map` 逐格与导出图相同，PGM 的 SHA-256 为 `ab7a7e8f4bf5bae9e06b373db57c351837cf9c77ff232b3337eb6a0849f542fa`。录包和地图以只读方式输入，派生文件写到 `log/navigation_stage_d`。 [修补图对齐清单](data/go2/nav_map_patched/alignment.yaml) · [手工补丁](data/go2/nav_map/nav_map_patch.json)

## 定位与运动管理

- FAST-LIO 使用 MID360 的逐点绝对纳秒计算扫描起止时标。有界 IMU 插值覆盖整段传播，采集时标间隙与单调时钟接收超时分别检查。失效后停发里程计、注册点云和 TF。恢复需要后续连续 0.5 秒静止 IMU 数据、重建局部地图、连续三帧有效扫描。回放时钟回跳锁定本会话，重新播放需要新会话。
- BTC 使用同一局部恢复代次中的三帧共识，经带会话、代次和请求编号的 `Reinitialize` 服务交接。配对里程计迟到时，同一请求最多提交三次。持续定位拒绝旧代次请求，对同一请求重试只应用一次，发布独立的纠正质量、时标和状态。超过 6 秒没有可信纠正，或纠正超过 0.75 m 或 0.25 rad 时进入等待新初值。阶段 D 回放的 ICP 调度上限默认为 3 Hz，沿用阶段 C 的匹配质量和一致性门槛。
- 定位失效使运动入口清掉旧任务和缓存速度，导航门控暂停 Nav2。恢复后清理并等待两张代价地图的新数据。模拟执行需显式启用、匹配当前定位代次，并持有新 `NavigateToPose` 和 `FollowPath` 任务。`/cmd_vel_safe` 仅转发当次有效指令。上游命令和模拟接收器分别使用 0.50 秒单调时钟看门狗。 [Foxy 代价地图清理服务](https://raw.githubusercontent.com/ros-navigation/navigation2/0.4.7/nav2_costmap_2d/src/clear_costmap_service.cpp)

## 原始 `t1` 回放

完整 1× 回放 76.40 秒。以首条存储时标为零，主断流前在 14.07 秒取得可信地图位姿。检测到 14.56 秒的 IMU 接收超时后，定位进入同一个失效代次，覆盖指南中约 16～20 秒的多次间断。包尾静止后，于 72.87 秒取得新代次地图位姿，随后收到 35 个新位姿并通过独立地图纠正，fitness 为 0.993。最大相邻局部位移为 0.102 m，任一 IMU 积分子步均小于 16 ms。包尾的新 Nav2 任务产生了模拟运动指令。 [自然断流数据](log/navigation_stage_d/t1_short_window/report.json) · [节点日志](log/navigation_stage_d/t1_short_window/launch.log)

原包的初始交接和包尾静止窗口较短。2 Hz 初测时，个别回放在窗口内未凑齐可信的三帧匹配，运动入口维持关闭。最终原包验收采用 3 Hz ICP 调度上限及 4 个 OpenMP 线程，保持匹配质量门槛。人工断流录包在 2 Hz 下提供可重复的完整恢复验证。

## 人工断流回放

从 `t1.db3` 的同一静止片段生成 84 秒录包，按固定周期平移存储时标、采集头和逐点绝对时标。三种丢包在 1× 回放中依次注入，ICP 调度上限为 2 Hz。表内恢复时间从注入窗口结束算起，地图定位要求取得新的有效位姿。

| 故障 | 实测采集时标间隙 | FAST-LIO 恢复 | 地图定位恢复 |
| --- | ---: | ---: | ---: |
| 雷达单断 | 0.600 s | 0.55 s | 5.92 s |
| IMU 单断 | 0.165 s | 0.58 s | 4.41 s |
| 双路断流 | 雷达 3.300 s，IMU 3.204 s | 0.58 s | 3.57 s |

四个健康代次各有一次 BTC 交接及后续独立地图纠正。全部 785 个局部位姿使用实测扫描末时标，最大 IMU 积分步长为 9.17 ms，最大相邻局部位移为 1.00 cm。持续定位发布了 475 个严格递增的地图位姿，398 次 TF 对比均满足 1 mm 和 0.01° 容差。每次故障均关停运动入口，故障窗口内运动指令维持为零。四个代次的新 Nav2 任务共经安全入口输出 108 条非零指令。旧代次的定位初值被拒绝。回放结束后注入 1 秒时钟回跳，FAST-LIO 保持失效锁定。 [注入时序清单](log/navigation_stage_d/stationary_faults_84s.json) · [回放数据](log/navigation_stage_d/controlled_acceptance/report.json) · [生命周期与停止日志](log/navigation_stage_d/controlled_acceptance/launch.log)

## 地图定位和模拟执行

独立测试驱动真实的持续定位节点。里程计迟到时，首次请求等待配对，补齐里程计后重发同一请求成功。点云失配后 6.12 秒触发地图纠正超时。在同一局部代次重新交接后，独立匹配的 fitness 为 0.973。随后注入 1.1 m 的纠正跳变，节点拒绝发布跳变后的位姿并再次等待初值。相同请求的重复提交只有一次生效，旧代次请求被拒绝。 [地图定位故障数据](log/navigation_stage_d/map_tracking_verified/report.json)

模拟接收器测试覆盖默认停止、限幅、NaN、旧任务积压速度、任务取消、局部和全局定位失效、时钟停滞及回跳。中断 `/cmd_vel_nav` 后，监督器在 0.505 秒清零。强制结束监督器后，模拟接收器在收到最后一条 `/cmd_vel_safe` 后 0.515 秒独立停机，重发过期速度仍保持停止。任务取消和定位失效的模拟停机延迟均小于 4 ms。 [模拟接收器数据](log/navigation_stage_d/motion_verified/report.json)

## 编译和复现

工作区编译通过 7 个包。`go2_navigation` 与 `btc_desc` 共 28 项测试通过，包含地图读写、地图编辑、导航几何和 BTC 测试。阶段 D 新增及修改的 Python 入口、运动节点和验收脚本通过 `ty` 检查。阶段 C 的旧入口继续使用修补图完成原始 `t2` 录包 1× 回归。NavFn 生成 27 个路径点，DWB 输出有效速度，局部代价地图对比将 212 个扫描落点与致命格匹配。 [编译日志](log/navigation_stage_d/build_final.log) · [回归测试日志](log/navigation_stage_d/tests_final.log) · [阶段 C 回归](log/navigation_stage_d/stage_c_regression/report.json)

从工作区根目录运行以下命令。每个回放使用一个空闲的本机 ROS 域。

```bash
source /opt/ros/foxy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-up-to go2_navigation
source scripts/navigation_env.bash
export ROS_LOCALHOST_ONLY=1 OMP_NUM_THREADS=2 OMP_WAIT_POLICY=PASSIVE
mkdir -p log/navigation_stage_d
stage_d_run=$(mktemp -d "$PWD/log/navigation_stage_d/repro.XXXXXX")

python3 src/go2_navigation/test/make_recovery_bag.py --output "$stage_d_run/faults.db3"
ROS_DOMAIN_ID=160 python3 src/go2_navigation/test/check_stage_d_recovery.py \
  --bag "$stage_d_run/faults.db3" --fault-manifest "$stage_d_run/faults.json" \
  --icp-rate-hz 2.0 --output-dir "$stage_d_run/controlled"
ROS_DOMAIN_ID=165 OMP_NUM_THREADS=4 python3 src/go2_navigation/test/check_stage_d_recovery.py \
  --output-dir "$stage_d_run/t1"
ROS_DOMAIN_ID=164 python3 src/go2_navigation/test/check_stage_d_map_tracking.py \
  --output-dir "$stage_d_run/map_tracking"
ROS_DOMAIN_ID=162 python3 src/go2_navigation/test/check_stage_d_motion.py \
  --output-dir "$stage_d_run/motion"
```

`navigation_recovery_replay.launch.py` 默认加载修补图和 `t1`，启用静止恢复和模拟接收器。离线验证采用阶段 B 的参考安装外参。运动中的重初始化、实机控制权切换和物理停步距离属于后续验证。
