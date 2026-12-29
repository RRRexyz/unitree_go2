# RViz 静态位姿与 Nav2 全局规划开发任务

## 目标

启动一个 RViz 窗口，在 `map_nav` 坐标系下显示手工修补后的二维地图和 Go2 的位置、朝向。机器人位姿取自 `t2.db3` 包尾的实测静止帧。操作者选择工具栏的 **2D Goal Pose**，在地图上按住鼠标左键并拖动以指定目标朝向。松开后，RViz 显示 Nav2 计算的全局路径。再次选点时，路径应更新，机器人仍固定在同一个录包位姿。

用 Foxy 原生工具 `rviz_default_plugins/SetGoal` 完成点选。它发布 `geometry_msgs/msg/PoseStamped`，默认话题名为 `goal_pose`，在本演示配置中设为 `/planner_preview/goal`。`2D Pose Estimate` 是定位初值工具。现有阶段 C 的 `Navigation2 Goal` 通过 Nav2 面板发送导航任务。本任务使用独立的静态场景和规划 action。 [Foxy RViz 目标工具](https://raw.githubusercontent.com/ros2/rviz/foxy/rviz_default_plugins/src/rviz_default_plugins/tools/goal_pose/goal_tool.cpp) · [Foxy Nav2 面板目标工具](https://raw.githubusercontent.com/ros-navigation/navigation2/0.4.7/nav2_rviz_plugins/src/goal_tool.cpp)

## 输入与参考帧

- 使用当前 ROS 2 Foxy 和工作区 Nav2 0.4.7。构建和启动沿用 `scripts/navigation_env.bash`，界面标签使用英文。 [阶段 C 复验](NAVIGATION_STAGE_C_REPORT.md) · [阶段 D 验收](NAVIGATION_STAGE_D_REPORT.md)
- 默认读取 `data/go2/nav_map_patched/alignment.yaml`，由 `go2_navigation.map_io.read_aligned_grid` 校验地图 YAML、PGM 和几何。当前图为 1465 × 750，分辨率 0.10 m，原点 `(-81.5, -61.0, 0.0)`，自由、未知、占据格数依次为 243619、820594、34537。PGM SHA-256 为 `ab7a7e8f4bf5bae9e06b373db57c351837cf9c77ff232b3337eb6a0849f542fa`。录包、地图和手工补丁作为只读输入。 [修补图清单](data/go2/nav_map_patched/alignment.yaml) · [地图读写](src/go2_navigation/go2_navigation/map_io.py)
- `data/go2/t2.db3` 有效记录为 `/livox/lidar` 和 `/livox/imu`，SHA-256 为 `41b88a8aa8997197fdba4fdeca1ba02edfa9d9d09e03bc2e551f7520dc5ac147`。静止帧的导航位姿应从该包的定位回放取得。 [阶段 A 输入与定位](NAVIGATION_STAGE_A_REPORT.md) · [导航适配](src/go2_navigation/src/nav_adapter.cpp)

以下是任务设计时从本机阶段 B 回放数据中核对的参考，原图与修补图的 `T_map_nav_map` 相同。候选起点和目标均已对照修补图检查栅格，本轮生成的实际快照及 NavFn 路径见文末。

| 项目 | 参考值 |
| --- | --- |
| 首条录包存储时标 | `1796891647397008226 ns` |
| 位姿测量时标 | `1796891766611423254 ns`，相对首条存储时标约 119.214 s |
| 同帧 `map_nav → base_footprint` | `x ≈ 38.076590 m`，`y ≈ 0.172475 m`，`yaw ≈ 3.036509 rad` |
| 包尾静止证据 | 118.944–119.444 s 内有 101 条 IMU。角速度模长 P95 约 0.031 rad/s，加速度模长相对标准差 1.25%，局部平移偏离选中帧最多 7.1 mm |
| RViz 可点选的参考目标 | `x ≈ 36.684312 m`，`y ≈ 0.319321 m`，朝向可取 `yaw ≈ 3.036509 rad` |
| 修补图上的参考直线 | 起终点均为自由格。按约 0.05 m 采样，离未知或占据格中心的最近距离约 1.82 m |

参考数据来自 [阶段 B 回放记录](log/navigation_stage_b/map_update.dbyOrg/replay/replay_poses.json) 和同轮适配诊断。`log/` 是本地验收产物。缺少旧日志时，用阶段 C 的 `navigation_replay.launch.py` 以 1× 回放 `t2`，指定修补图、`tracking_recovery:=false`、`simulated_motion:=false` 和 `rviz:=false`，重新采集位姿。可复用阶段 B 验收器中的同帧记录逻辑。 [同帧采集与检查](src/go2_navigation/test/check_stage_b_replay.py) · [回放入口](src/go2_navigation/launch/navigation_replay.launch.py)

## 实现方案

```mermaid
flowchart LR
    M[MapServer] -->|/map| R[RViz]
    M -->|/map| P[Nav2 Planner Server]
    S[t2 stationary snapshot] -->|Static TF| P
    S -->|Robot Pose| R
    R -->|2D Goal Pose| B[Preview Node]
    B -->|ComputePathToPose| P
    P -->|Action result| B
    B -->|Global Path| R
```

### 1. 生成可复用位姿快照

1. 以包尾为优先搜索窗口。检查 IMU 在约 0.5 秒内至少有 80 条连续样本、角速度模长 P95 低于 0.05 rad/s、加速度模长相对标准差低于 3%，并检查局部位姿漂移。参考帧附近的同帧定位和适配状态应可信。
2. 按同一个测量时标保存 `map_nav → odom_nav` 和 `odom_nav → base_footprint`，将两者合成为 `map_nav → base_footprint`，得到平面位置与四元数。优先使用上表时标，重跑时如采样稍有变化，可选择同一静止窗口中实际取得的可信帧，并记录实际时标和采样结果。校验起点在修补图的已知自由区，并保留阶段 C 参考足迹所需的净空。
3. 将固定起点保存成小型 YAML，例如 `src/go2_navigation/config/planner_preview_pose.yaml`。记录包路径和校验和、原始位姿测量时标、IMU 窗口、父子坐标系、`xyz`、`quaternion_xyzw`、地图图像校验和及可点选的参考目标。整数纳秒和小数位姿保留原精度。启动时校验快照与地图版本的配对。

### 2. 启动独立的全局规划场景

- 新建 `planner_preview.launch.py`，启动 MapServer、Planner Server、一个 lifecycle manager、演示节点及 RViz。MapServer 的 `yaml_filename` 指向核验后的 `map_nav.yaml`，`frame_id` 设为 `map_nav`，发布 `/map`。生命周期管理节点按 `map_server`、`planner_server` 的顺序配置并激活。`rviz` 默认 `true`，支持 `rviz:=false` 做无界面验收。按现有包的方式安装 launch、参数、RViz 配置和演示节点。
- 演示节点保留一条静态 `map_nav → base_footprint` TF，并用同一数值以 Reliable、Transient Local 发布 `/planner_preview/robot_pose`（`PoseStamped`）。运行时各节点统一用当前 ROS 系统时间，`use_sim_time=false`。录包时标留在快照元数据中，场景在回放结束后可单独启动。规划场景的逻辑只依赖地图、固定姿态和目标请求。
- 从 `nav2_foxy.yaml` 提取规划参数。使用 `nav2_navfn_planner/NavfnPlanner`，插件 ID 为 `GridBased`，沿用 Dijkstra、0.50 m 参考半径及 0.65 m 膨胀半径。全局代价地图采用 `map_nav` 和 `base_footprint`，使用非滚动的静态地图层与膨胀层，`track_unknown_space: true`、`allow_unknown: false`。演示的 `GridBased.tolerance` 设为 `0.0`，使不可达目标直接报失败。 [阶段 C Nav2 参数](src/go2_navigation/config/nav2_foxy.yaml) · [Foxy NavFn 行为](https://raw.githubusercontent.com/ros-navigation/navigation2/0.4.7/nav2_navfn_planner/src/navfn_planner.cpp)
- 演示节点等待带有效几何的 `/map`、静态 TF、首张对应的全局代价地图以及处于 active 状态的规划器。就绪前收到的点击应提示正在准备。演示及终端检查在同一个空闲的本机 ROS 域中运行。

### 3. 衔接目标工具与规划结果

1. 创建 `/planner_preview/goal` 订阅。目标应使用 `map_nav`，坐标和四元数应有限且有效，落点应在图内的自由格。对地图外、占据、未知、不可达或格式错误的目标，记录英文失败原因并清空路径。
2. 异步向 `/compute_path_to_pose` 发送 `nav2_msgs/action/ComputePathToPose`，填写 `pose` 和 `planner_id: GridBased`。Foxy 的 action 从代价地图 TF 读取起点，目标接口只包含这两个字段。检查 action 状态和 `result.path`。Foxy NavFn 可能只在 `Path.header` 上填写坐标系，路径按该头部在 `map_nav` 中解释。 [Foxy action 定义](https://raw.githubusercontent.com/ros-navigation/navigation2/0.4.7/nav2_msgs/action/ComputePathToPose.action) · [Foxy Planner Server](https://raw.githubusercontent.com/ros-navigation/navigation2/0.4.7/nav2_planner/src/planner_server.cpp)
3. 将当前请求成功返回的 `nav_msgs/msg/Path` 发布到 `/planner_preview/path`。用请求编号约束并发回调，连续点选时以最新目标为准。收到新目标时清空上次结果，拒绝、超时或返回空路径时保持空显示。空路径消息也要带 `map_nav` 头部。路径发布与 RViz 订阅均用 Reliable、Transient Local、深度 1，使晚启动的 RViz 也能收到当前结果。Nav2 自带的 `/plan` 可用于调试核对。
4. 新建 `planner_preview.rviz`。固定坐标系为 `map_nav`，使用俯视正交视图，默认取景包含参考起点及附近道路。启用 `/map` 的 `Map`、`/planner_preview/robot_pose` 的 `Pose` 朝向箭头、`/planner_preview/path` 的 `Path`，以及指向 `/planner_preview/goal` 的 `SetGoal`。地图和姿态订阅使用 Transient Local，路径显示的 Buffer Length 为 1。 [现有 RViz 配置](src/go2_navigation/config/navigation.rviz) · [Foxy RViz 路径显示](https://raw.githubusercontent.com/ros2/rviz/foxy/rviz_default_plugins/src/rviz_default_plugins/displays/path/path_display.cpp)

## 验收

以下是开发完成后的启动契约。两终端都在工作区根目录加载同一环境并设置同一个空闲本机域。

```bash
source /opt/ros/foxy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-up-to go2_navigation
source scripts/navigation_env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=170
ros2 launch go2_navigation planner_preview.launch.py
```

| 验收项 | 通过条件 |
| --- | --- |
| 地图与固定起点 | `/map` 的原点、分辨率和逐格内容与校验后的修补图一致。`tf2_echo map_nav base_footprint` 与快照一致，多次查询及连续点选时位姿稳定。 |
| 有效目标 | 在 RViz 点击参考目标，或向同一个 `/planner_preview/goal` 发布等价消息。收到真实 `ComputePathToPose` 成功结果，且 `Path` 可视。路径与固定起点、目标的平面误差均不超过约 0.15 m。沿线每 0.05 m 取样，均在已知自由格，检查代价地图上无致命碰撞。 |
| 目标更新与异常 | 连续点击两个目标，最终显示后一条路径。点击未知格、占据格、图外及不可达目标，路径清空且记录原因。随后点击有效目标可再次规划。 |
| 独立性和回归 | 用 `rviz:=false` 通过话题、TF 和 action 验收。演示运行数分钟后仍可点选规划，`/cmd_vel`、`/cmd_vel_nav`、`/cmd_vel_safe` 的发布者计数均为 0。阶段 C、D 原入口仍可使用各自原参数。 |
| 界面证据 | 保存地图、机器人箭头和点击后路径同屏的截图，并记录所用快照、目标和路径长度。阶段 C 已记录本机 WSL 的 RViz 地图着色器链接问题。若该环境继续复现，分别记录 ROS 话题验收和实际渲染结果，并在可正常渲染的 RViz 环境补做界面验收。 [阶段 C 的 RViz 日志](log/navigation_stage_c/rviz_software.gla_woiv/launch.log) |

## 实现与验收结果

新入口为 `planner_preview.launch.py`。默认加载修补图和实测位姿快照，并在 RViz 中启用 **2D Goal Pose**、`Patched Map`、`Robot Pose` 和 `Nav2 Global Path`。启动后等终端出现 `Ready to plan`，即可在白色自由区拖选目标。 [启动入口](src/go2_navigation/launch/planner_preview.launch.py) · [RViz 配置](src/go2_navigation/config/planner_preview.rviz) · [演示节点](src/go2_navigation/go2_navigation/planner_preview.py)

重新以 1× 回放 `t2` 并加载修补图，阶段 A 定位交接与阶段 B 数据验收均通过。以时标 `1796891766611423254 ns` 的同帧 TF 生成实际快照，起点为 `(38.141839, 0.197477) m`，朝向 `3.027797 rad`。半秒静止窗口有 101 条 IMU，最大采样间隔 6.04 ms，回放局部位姿相对选中帧的最大平移偏差为 20.4 mm。快照的参考目标为 `(36.750894, 0.356447) m`。 [回放验收](log/navigation_rviz_planner/replay/check.log) · [已安装的快照源文件](src/go2_navigation/config/planner_preview_pose.yaml)

在本机独立图形窗口中，用 **2D Goal Pose** 实际点选了两个目标。两条显示路径均与 Nav2 `/plan` 一致，路径采样在已知自由格内，且通过全局代价地图检查。两次点选前后的机器人 TF 和姿态箭头保持一致。

| 点选 | RViz 发布的目标 `(x, y)` m | 路径点 | NavFn 路径长度 |
| --- | --- | ---: | ---: |
| 第一次 | `(36.754, 0.362)` | 27 | 1.41 m |
| 第二次 | `(35.585, 0.792)` | 52 | 2.64 m |

![RViz 第二次点选后的全局路径](log/navigation_rviz_planner/rviz/rviz_global_path.png)

本机 WSL 启动时仍记录一次已知的 GLSL 着色器链接错误，实际窗口显示了修补图、机器人箭头和蓝色路径。 [图形验收数据](log/navigation_rviz_planner/rviz/report.json) · [第一次点选截图](log/navigation_rviz_planner/rviz/first_path.png) · [RViz 日志](log/navigation_rviz_planner/rviz/launch.log)

无界面验收逐格确认 `/map` 与修补图一致，错误坐标系、图外、未知、占据和不可达目标均清空路径。保持 125 秒后，机器人 TF 原值一致且仍可请求新路径。三个速度话题发布者计数均为 0。Foxy 工作区 7 个包编译通过，导航及 BTC 的 28 项测试通过，新增 Python 代码通过 `ty` 检查。 [长时无界面验收](log/navigation_rviz_planner/headless_final/report.json) · [目标输入回归](log/navigation_rviz_planner/input_regression/report.json) · [编译日志](log/navigation_rviz_planner/build_final.log) · [回归测试日志](log/navigation_rviz_planner/tests.log)

重建快照和验收的命令如下。运行前从仓库根目录加载 `scripts/navigation_env.bash` 并选用空闲本机域。

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=173 python3 src/go2_navigation/test/check_stage_b_replay.py \
  --alignment data/go2/nav_map_patched/alignment.yaml \
  --output-dir log/navigation_rviz_planner/replay_new
python3 src/go2_navigation/test/extract_planner_preview_pose.py \
  --capture log/navigation_rviz_planner/replay_new \
  --output log/navigation_rviz_planner/planner_preview_pose_new.yaml
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=170 python3 src/go2_navigation/test/check_planner_preview.py \
  --hold-seconds 125 --output-dir log/navigation_rviz_planner/headless_recheck
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=171 python3 src/go2_navigation/test/check_planner_preview.py \
  --rviz --output-dir log/navigation_rviz_planner/rviz_recheck
```

`snapshot:=<路径>` 可将入口指向新生成的快照。图形验收程序提示后，在窗口中依次点选两个自由区目标。
