# Go2 在线全局重定位实施方案

**交付目标**　机器人在已建图区域启动后，自动从实时点云估计一份可信的六自由度初始位姿。`prior_map_localization` 接管后，停止全局检索和重定位 ICP，继续输出 `/localization` 与 TF。

**适用基线**　`unitree_go2` 工作区，Git 短提交 `091c024`，Ubuntu 20.04、ROS 2 Foxy、C++17。文中的源码路径均相对工作区根目录 `/home/rex/project/unitree_go2`。本文件是待实施的设计。标为“新增”的接口、配置、命令和测试需先实现。

## 1. 执行顺序与完成条件

| 顺序 | 执行内容 | 进入下一步的证据 |
|---|---|---|
| A | 按第 2 节预检，在修改源码前执行第 9.2 节留存离线结果 | 已确认地图与库共用同一建图坐标系，记录了对照组路径 |
| B | 在 `btc_desc` 中抽出只读的单帧 BTC 查询 | 同一批点云与离线查询结果可对照，长期查询时库大小保持不变 |
| C | 增加同步、异步调度、ICP 和多帧验证 | 变换方向、回退、过期、运动中一致性及并发测试通过 |
| D | 增加 ROS 节点、定位专用配置、启动文件和观测工具 | 能用 `dry_run:=true` 回放，确认候选只进入诊断通道 |
| E | 在隔离环境启动三个节点，执行一次自动交接 | 只发布一次正确时标的初值，下游持续输出定位和 TF，旧脚本仍可独立使用 |

**首版边界**　保留离线建库、离线查询、人工初始化和持续定位的原有入口。新增一个进程 `btc_relocalization_node`，在进程内调用 BTC 和 `fast_robust_icp_core`。首版不在线增删库帧、不做位姿图优化、不自动重置已经工作的定位节点。失定位恢复见第 10 节。

```text
离线  map.db3 + 建图里程计 → ros2bag_extract → btc_desc_get_node → btc_db.bin
      同次建图的 FAST-LIO 地图分片 → 合并后的 map.pcd

在线  /livox/lidar + /livox/imu → FAST-LIO
      /cloud_registered_body(t) + /Odometry(t)
          → btc_relocalization_node
              ├─ BTC 查询只读的 btc_db.bin → 粗位姿
              ├─ Relocalizer 在 map.pcd 裁剪子图 → 精位姿
              └─ 质量检查 + 多帧一致性 → /initialpose（一次）
      /initialpose + /cloud_registered + /Odometry + map.pcd
          → prior_map_localization_node → /localization 和 map → camera_init
      FAST-LIO 独立负责 camera_init → body
```

## 2. 先核对工作区和输入

### 2.1 已有实现与改动依据

| 已有位置 | 当前行为及接入约束 |
|---|---|
| `src/btc_desc/app/btc_desc_get.cpp` | 建库前已将每帧点云变换到地图系。匹配结果无需再左乘候选帧的地图位姿。 |
| `src/btc_desc/app/btc_desc_query.cpp` | 一次性读取 PCD 序列并写 CSV。`no_pose=true` 表示保持查询云原坐标。取其单帧算法，移除在线路径上的文件中转。 |
| `src/btc_desc/src/btc.cpp`、`src/btc_desc/include/btc.h` | `GenerateBtcDescs` 追加历史数据，`candidate_verify` 使用 `plane_cloud_vec_.back()`。现有 `SearchLoop` 只返回最佳候选。 |
| `src/fast_robust_icp/include/fast_robust_icp/relocalization.h`、`src/fast_robust_icp/src/relocalization.cpp` | `Relocalizer::load_map` 建索引，`relocalize` 接受原始查询点及本帧初值。`result.transform` 已包含初值。 |
| `src/FAST_LIO/src/laserMapping.cpp` | `publish_frame_body` 把运动补偿后的点转到 IMU 的 `body` 系。两路点云和里程计均使用 `lidar_end_time`。 |
| `src/prior_map_localization/src/localization_node.cpp` | `initialize` 启动时等待一次合法初值。里程计订阅深度 200，支持初值时刻精确匹配或前后插值。之后按同一时标配对世界系点云和里程计。 |
| `src/prior_map_localization/src/global_localization.cpp` | 跟踪阶段已有两级 RICP 纠正。定位节点每 2 秒尝试一次地图纠正，每 20 ms 按最近里程计发布定位，重复时标不代表新测量。 |

### 2.2 预检命令

以下命令在 WSL Ubuntu 的 Bash 中执行。先记录 `git status`，保留已有改动。不要用 `--force` 重建原数据，也不要覆盖现有地图分片。

```bash
cd /home/rex/project/unitree_go2
source /opt/ros/foxy/setup.bash
git rev-parse --short HEAD
git status --short --branch
export DB=/home/rex/data/go2/btc_input/map/btc_db.bin
export MAP="$PWD/src/FAST_LIO/PCD/map.pcd"
export BAG=/home/rex/data/go2/t1.db3
export BTC_CFG="$PWD/src/btc_desc/config/config_outdoor.yaml"
sha256sum "$DB" "$MAP" "$BTC_CFG" "$BAG"
python3 - <<'PY'
import os, sqlite3, struct
from pathlib import Path
for key in ("DB", "MAP", "BTC_CFG", "BAG"):
    p = Path(os.environ[key])
    assert p.is_file() and p.stat().st_size > 0, p
with open(os.environ["DB"], "rb") as f:
    magic, n = struct.unpack("<8sI", f.read(12))
assert magic == b"BTCDBDB2" and 0 < n <= 20000, (magic, n)
print("BTC frames", n)
with sqlite3.connect(Path(os.environ["BAG"]).as_uri() + "?mode=ro", uri=True) as db:
    for name, expected in (("/livox/lidar", "sensor_msgs/msg/PointCloud2"),
                           ("/livox/imu", "sensor_msgs/msg/Imu")):
        topic_id, msg_type = db.execute(
            "SELECT id,type FROM topics WHERE name=?", (name,)).fetchone()
        count = db.execute("SELECT COUNT(*) FROM messages WHERE topic_id=?",
                           (topic_id,)).fetchone()[0]
        assert msg_type == expected and count > 0, (name, msg_type, count)
        print(name, msg_type, count)
PY
```

本机建库文件为 V2 格式，共 3,100 帧。`map.pcd` 带有 3,652,174 个点，`t1.db3` 含 739 帧雷达数据。下表供核对本次基线。更换场景时记录新的对应关系和校验值，文件哈希只能标识版本。

| 输入 | 本次基线 SHA-256 |
|---|---|
| `btc_db.bin` | `c320a42dce5ce920cd1b8384b76198d35e4ed5f2a834ea64906f40f7216086bd` |
| `map.pcd` | `8b50b6ac55b61a7462702d20fcfe05ba2846f04315f73e18e2d8aab17802f762` |
| `config_outdoor.yaml` | `4659a92bd065064c2c4020d25f6fc02b6762bbdbaaa5755f78094a14b191bee4` |
| `t1.db3` | `4d986339bd148fdc6788915ecd37562f188868875ba16d60ba1c2678575d8007` |

- 核对 `btc_input/map/pose.txt` 的来源、建图轨迹原点、重力方向、米制单位和雷达到 IMU 的外参。ICP 和定位节点必须使用同一份 `map.pcd`。若全局 PCD 经人工平移或旋转，先统一地图和建库位姿并重建对应库，避免把不同坐标系都命名为 `map`。
- 用建库序列中分布在不同区域的若干帧，按 `pose.txt` 变到地图系后与 PCD 叠加，检查地面、墙面和高度。若存在一致的错位，先查地图来源与外参。不能确认对应关系时只做诊断回放。
- 当前 `btc_desc_get.launch.py` 写入 `map/btc_db.bin`，旧 `btc_desc_query.launch.py` 仍引用 `campus1_db` 与 `campus1_query`。新入口显式传入 Go2 的路径，保留旧入口。回放选 `t1.db3`，避免用建库帧查询自身。

## 3. 话题、坐标系和时间约定

约定 `T_A_B` 将 B 系中的点坐标变换到 A 系，`p_A = T_A_B · p_B`。`odom` 是本文对 FAST-LIO 世界系 `camera_init` 的简称，`body` 是 FAST-LIO 的 IMU 系。保留三维平移和完整旋转。消息四元数按 `x,y,z,w` 写入，Eigen 构造函数按 `w,x,y,z` 传参并归一化。

| 方向 | 话题与 ROS 2 类型 | 约定 |
|---|---|---|
| 订阅 | `/cloud_registered_body` · `sensor_msgs/msg/PointCloud2` | `header.frame_id=body`，点云已在 body 系。按字段读取 XYZ，强度可缺省。 |
| 订阅 | `/Odometry` · `nav_msgs/msg/Odometry` | `header.frame_id=camera_init`，`child_frame_id=body`。与点云使用同一非零纳秒时标。 |
| 订阅 | `/localization` · `nav_msgs/msg/Odometry` | 检测已有定位或交接后的下游输出。期望 `map` 和 `body`。 |
| 仅原定位节点订阅 | `/cloud_registered` · `sensor_msgs/msg/PointCloud2` | 坐标系为 `camera_init`。原定位节点内部再转回 body，保持此接线。 |
| 发布 | `/initialpose` · `geometry_msgs/msg/PoseWithCovarianceStamped` | 仅正式模式，`header.frame_id=map`，时间为通过验证的那次扫描时标，位姿为 `T_map_body`。 |
| 新增诊断 | `~/verified_pose` · `geometry_msgs/msg/PoseWithCovarianceStamped` | 通过多帧验证时输出拟交接位姿，字段和正式消息相同。可在试跑模式下观察。 |
| 新增诊断 | `~/status` · `diagnostic_msgs/msg/DiagnosticArray` | 每秒一次及状态切换时发布。记录状态、计数、得分、耗时、拒绝原因，详见第 6 节。 |

对第 `i` 个同步帧，整个处理链必须使用同一个快照。

```text
O_i = T_camera_init_body(t_i)        来自 /Odometry
B_i = T_map_body_btc(t_i)           BTC 对 body 系点云的完整粗位姿
P_i = result.transform              ICP 最终位姿，内部已计算 ΔT_icp · B_i
D_i = P_i · inverse(O_i)            T_map_camera_init，供多帧一致性检验

发布的初值 = (frame_id="map", stamp=t_i, pose=P_i)
下游建立   T_map_camera_init = P_i · inverse(O_i)
下游输出   T_map_body(t) = T_map_camera_init · T_camera_init_body(t)
```

**禁止重复应用变换。** 给 `relocalize` 的源点保持 body 系，不预乘 `B_i`。不得再乘候选库帧位姿、雷达外参或 BTC 初值。不要把 `D_i` 直接发到 `/initialpose`。将来若接入原始雷达系点云，才使用 `T_map_body = T_map_lidar · inverse(T_body_lidar)`，同时重新核对扫描时标与运动补偿。

**使用原始时标。** 从 ROS 消息直接复制 `header.stamp`，匹配键用有符号 64 位纳秒。绕开 PCL 的微秒时间戳往返和浮点秒转换。禁止用求解完成时间或零时标替代。零时标会令现有定位节点使用收到初值后的首个同步帧，运动中会产生偏差。

## 4. 逐文件实施清单

先完成算法层并用测试驱动，再接 ROS。下表中除 FAST-LIO 专用配置外，文件路径均相对 `src/btc_desc/`。

| 文件 | 动作 | 实现责任 |
|---|---|---|
| `include/btc.h`、`src/btc.cpp` | 修改 | 分离单帧特征和持久库，增加只读单帧查询，保留离线 API 和二进制格式。 |
| `include/btc_relocalizer.hpp`、`src/btc_relocalizer.cpp` | 新增 | 定义同步帧、候选、精配准、质量检查、时间窗口及一致性计算。算法单测无需运行 ROS 图。 |
| `app/btc_relocalization_node.cpp` | 新增 | 参数、订阅、同步缓存、工作线程、状态机、交接、诊断和退出清理。 |
| `config/relocalization.yaml`、`launch/btc_relocalization.launch.py` | 新增 | 提供第 5 节参数。launch 只启动新节点，复用已安装的算法配置。 |
| `CMakeLists.txt`、`package.xml` | 修改 | 新目标、依赖、安装和测试。保留两个离线可执行文件。 |
| `test/test_btc_query.cpp`、`test/test_relocalizer.cpp` | 新增 | 小型确定性夹具、矩阵方向、并发、有界缓存、门限、状态转换及回归测试。 |
| `test/check_relocalization.py` | 新增 | 只订阅的回放验收工具，检查第 8 节输出并保存报告，禁止发布初始位姿。 |
| `src/FAST_LIO/config/mid360_localization.yaml`（相对工作区） | 新增 | 从当前 `mid360.yaml` 派生定位配置，保留原建图配置。 |

### 4.1 把 BTC 单帧查询与持久数据库分离

1. 启动时用 `load_config_setting` 读取 OpenCV 格式的 `config_outdoor.yaml`，然后仅在在线实例中设 `config.skip_near_num_ = 0`。该文件与 ROS 参数 YAML 分开加载。现有读取函数在打开失败时调用 `exit(-1)`，在线入口需先验证文件可读、格式和关键字段有效，再启动工作线程。
2. 实例化 `BtcDescManager`，只调用一次 `LoadBtcDatabase`。拒绝加载失败、无描述子、无平面云的旧格式、库帧编号越界或帧数 `N` 不在 `[1, 20000]` 的库。上限来自当前 `match_array[20000]`。无效配置报出路径和原因，以非零状态退出。
3. 将 `GenerateBtcDescs` 中的单帧提取逻辑抽成共用函数，返回局部 `{planes, binary, btcs}`。原建库入口仍按旧约定保存历史。在线 `QueryOne` 只持有本次特征，把 `query_planes` 显式传给检索和 `candidate_verify`，使用 `plane_geometric_verify(query_planes, db_planes[cand_id], pose)`。保留原 `SearchLoop` 入口兼容离线调用。禁止把本次查询追加到 `plane_cloud_vec_`、`history_binary_list_` 或 `data_base_`，也不调用 `AddBtcDescs`。
4. 在线跨序列查询将内部 `frame_number_` 固定为 `N`，库帧编号为 `0…N−1`。现有过滤条件为 `query_id − db_id > skip_near_num`，这样最后一帧也可命中。独立的 `uint64_t seq` 只用于在线调度和日志，避免 16 位描述子编号回绕。不要将无限递增的序号写入库结构。
5. 空点云、空平面、少于 3 个角点、空描述子或越界候选直接返回无匹配。生成三角形时以 `nearestKSearch` 实际返回的邻居数为循环上界。候选检索只读访问哈希表，使用 `find` 或 `at`。检查 `candidate_selector` 并行写 `vector<bool>` 和 `candidate_verify` 在 `par_unseq` 下加锁的路径。首版可令这两段在线计算串行，或改成每项独占普通数组元素、结束后归并，避免共享位写入和锁。
6. 保持现有最佳候选语义，返回 `cand_id`、`score` 和 `B_i`。`loop_transform.first` 为平移，`second` 为旋转。检查所有元素有限、旋转正交且行列式接近 +1。拒绝失败值 `cand_id < 0`。保留原算法内部的分数阈值，外层再应用在线门限。首版每个查询帧最多提交一次 ICP。

### 4.2 复用 fast_robust_icp

包含 `fast_robust_icp/relocalization.h`。构造 `RelocOptions` 后创建一个长期存活的 `Relocalizer`，启动时 `load_map(map_pcd_file, &error)` 一次，检查 `map_ready()` 和 `map_point_count()`。地图、KD-tree 和局部子图计算由该对象管理。无需启动 `fricp_node` 或 `fricp_reloc_node`。

下列是建议的内部数据流伪代码。`QueryOne`、`accept` 和 `consensus` 由本次实现，不能假设仓库中已有这些函数。

```text
Frame     = {epoch, seq, stamp_ns, received_steady, O_i, immutable_cloud_body}
Candidate = {frame, cand_id, score, B_i}
Verified  = {stamp_ns, O_i, P_i, D_i, score, fitness, rmse, source}

BTC worker:
    frame = take_latest_synced_frame()
    match = QueryOne(frame.cloud_body)
    if valid(match) and match.score >= btc_min_score:
        replace_pending_icp(Candidate(frame, match))

ICP worker:
    c = take_latest_candidate()
    reject_if_stale_or_cancelled(c)
    X = finite_body_xyz_as_3_by_N_matrix(c.frame.cloud_body)
    called = reloc.relocalize(X, c.B_i, &result, &error)
    reject_if_stale_or_cancelled(c)
    if called and accept(result):
        P_i = result.transform
        D_i = P_i * inverse(c.frame.O_i)
        submit_verified_to_state_machine(c, P_i, D_i, result)
```

- 从 `PointCloud2` 转为 `pcl::PointCloud<pcl::PointXYZI>`，剔除非有限和全零点。缺少强度时按 XYZ 读取并补零。为 ICP 构造 `Eigen::Matrix3Xd`，列向量依次为一个点的 XYZ。BTC 可用整帧，ICP 由库内参数裁剪。筛完点数过少时记原因并跳过。
- `RelocOptions::registration.method` 使用 `Method::RPPL`（5）或 `Method::PPL`（4）。显式映射第 5 节参数，关闭逐次迭代日志。库内先应用 BTC 初值，然后从单位增量求解并合成 `registration.transform * init`。
- 要求调用成功、`result.ok`、`result.source == "icp"` 同时成立。还要检查最终位姿、内点率、截尾 RMSE 及修正量都有限并满足门限。库在修正超限或内点率相对初值下降超过 0.01 时可退回 `source="init"`，这种结果只做诊断。
- 同时记录 `fitness_init`、`fitness_solved`、`rmse_init`、`rmse_solved`、`shift`、`shift_yaw_deg`、`note` 和 `ms`。库内 `max_refine_shift_xy`、`max_refine_shift_z` 分别限制水平合量和高度，`result.shift` 是三维范数，二者不可混用。

### 4.3 同步、调度与生命周期

- ROS 回调只完成基本校验、配对和入队。按 `header.stamp` 纳秒值精确配对两路消息，允许先云后里程计。校验坐标系、时间非零、有限位姿和非退化四元数。已提交的重复或较旧帧直接丢弃。每路未配对缓存上限 20，超限淘汰最旧项并计数。
- BTC 与 ICP 各用一个工作线程，各有一个容量为 1 的待处理槽。运行中的任务不被覆盖，新数据只替换尚未开始的旧任务。使用不可变共享快照，禁止把新点云与旧求解初值拼接。工作槽、时间线编号和退出标记由互斥量保护，条件变量使用包含退出条件的谓词。计算时释放队列锁，各算法对象只由所属工作线程使用。状态机和发布动作由同一串行执行上下文管理。
- 初始设置为 BTC 最多 5 Hz、ICP 最多每秒启动一次。只在有新数据时计算。分别用传感器时间判断 `latest_odom_stamp − t_i`，用单调时钟判断等待与求解耗时。任一超过 `max_result_age_s` 就丢弃。回放录制时标不得直接和系统当前时间相减。
- 时间线明显回退、FAST-LIO 重启或坐标系改变时，中止本轮验证，递增 `epoch`，清空配对缓存、待处理槽及一致性窗口。用较小的乱序容差区分迟到包和重启，首版可将里程计回退超过 1 s 视为新时间线。旧 epoch 的计算结果一律丢弃。交接一旦发出，时间重置也不得自动解除单次发布锁。
- 进程退出或完成交接时停止派发，唤醒等待线程，等待在途任务结束并丢弃过期结果。先 `join` 再销毁对象。退出时不得补发初值。

### 4.4 多帧一致性与位姿选取

首版使用最近 5 秒内 **3 个不同采集时刻** 的合格结果。按时间递增去重，每次追加后移除窗口外的结果，最多保留最近 3 个。无匹配帧不参与投票。对每一对 `i < j` 执行以下检查。

```text
P_pred_j = D_i · O_j
E_ij     = inverse(P_pred_j) · P_j
e_t      = norm(translation(E_ij))
e_R      = acos(clamp((trace(rotation(E_ij)) − 1) / 2, −1, 1)) · 180 / π
```

只有所有帧对都满足 `e_t ≤ 0.30 m` 且 `e_R ≤ 3°` 才通过。该判据用同一时刻的预测位姿和估计位姿比较，允许机器人运动。它检查的是 `D_i` 能否解释后续观测，避免直接对运动中的 `P_i` 求差。未通过时滑动窗口继续搜索，不对不同地点的假设做平均。通过时选最新帧的 `P_j` 和原始 `t_j`，发布前再次检查时效和 epoch。

## 5. 配置和构建约定

### 5.1 新增定位专用 FAST-LIO 配置

复制 `src/FAST_LIO/config/mid360.yaml` 到同目录的 `mid360_localization.yaml`。保留原文件的 `/**`、`ros__parameters` 和其余参数，只在副本中确认或修改以下值。

| 参数 | 值 | 用途 |
|---|---|---|
| `preprocess.lidar_type` | `4` | 当前工程的 MID360 PointCloud2 分支 |
| `publish.scan_publish_en` | `true` | 继续为原定位节点发布世界系点云 |
| `publish.scan_bodyframe_pub_en` | `true` | 为在线重定位提供 body 系点云 |
| `pcd_save.pcd_save_en` | `false` | 回放或定位期间不写建图分片 |

当前 `mid360_handler` 根据线号和方位角推算点的相对时间，未直接读取原始 `timestamp` 字段。运动速度较大时，若静态匹配正常而动态匹配明显下降，先核对扫描起止时标和去畸变效果。此项单独评估，不在本次接线中修改预处理算法。

### 5.2 新增节点参数文件

以下为 `src/btc_desc/config/relocalization.yaml` 的建议初值。阈值用于首轮实验，尚未通过带真值的在线标定。

```yaml
btc_relocalization_node:
  ros__parameters:
    dry_run: true
    btc_db_file: "/home/rex/data/go2/btc_input/map/btc_db.bin"
    map_pcd_file: "/home/rex/project/unitree_go2/src/FAST_LIO/PCD/map.pcd"
    cloud_topic: "/cloud_registered_body"
    odometry_topic: "/Odometry"
    initial_pose_topic: "/initialpose"
    localization_topic: "/localization"
    prior_node: "/prior_map_localization_node"
    map_frame: "map"
    odom_frame: "camera_init"
    body_frame: "body"
    skip_near_num: 0
    btc_rate_hz: 5.0
    icp_rate_hz: 1.0
    sync_queue_size: 20
    max_result_age_s: 2.0
    btc_min_score: 0.30
    method: 5
    voxel_leaf: 0.30
    submap_radius: 20.0
    submap_z_half: 20.0
    source_radius: 20.0
    normal_k: 10
    max_icp: 50
    eval_inlier_dist: 0.30
    eval_trim_ratio: 0.70
    accept_fitness: 0.80
    accept_rmse: 0.25
    max_refine_shift_xy: 1.0
    max_refine_shift_z: 1.0
    max_refine_yaw_deg: 3.0
    consensus_count: 3
    consensus_window_s: 5.0
    consensus_translation_m: 0.30
    consensus_rotation_deg: 3.0
    initial_position_std_m: 0.30
    initial_rotation_std_deg: 3.0
    handoff_timeout_s: 10.0
```

- `setting_path` 另由 launch 指向安装目录中的 `share/btc_desc/config/config_outdoor.yaml`。在线实例在加载后覆盖 `skip_near_num`。保持描述子提取参数与建库时一致。首版固定使用跨序列模式，拒绝非零间隔。
- 初始化时逐项声明并校验参数。频率、队列、时限、距离、先验标准差和迭代次数须为正，`source_radius ≤ submap_radius`，得分和内点率属于 `[0,1]`，截尾比例属于 `(0,1]`，`consensus_count ≥ 2`。窗口要能容纳预期采样次数。未知方法、无效路径或空地图直接报错退出。
- `accept_fitness` 的口径是 0.30 m 内点占比。`accept_rmse` 对应距离最小的 70% 点的截尾 RMSE，单位米。不要将它与持续定位节点的内点 RMSE 混为同一统计量。

### 5.3 CMake、依赖与 launch

1. 在 `btc_desc/package.xml` 补充 `sensor_msgs`、`nav_msgs`、`geometry_msgs`、`diagnostic_msgs`、`pcl_conversions`、`fast_robust_icp` 依赖。launch 运行依赖包含 `ament_index_python`、`launch`、`launch_ros`。测试依赖包含 `ament_cmake_gtest`、`rclpy`，验收工具检查 TF 时增加 `tf2_msgs`。保留现有 PCL、Eigen、OpenCV、Ceres、TBB 等依赖。
2. `CMakeLists.txt` 中用 `find_package` 找到新增依赖以及 `OpenMP`、`Threads`。建议把当前两次编译的 `src/btc.cpp` 提取为内部静态库 `btc_core`，复用现有头文件目录、`utils_lib`、`rclcpp::rclcpp`、PCL、OpenCV、Ceres、Eigen 和 TBB 的链接设置。离线两个节点和在线目标共用该库，避免重复编译及重复定义。
3. 新建算法目标 `btc_relocalizer`，链接 `btc_core`，通过 `ament_target_dependencies(... fast_robust_icp)` 引用已导出的静态库，并链接 `Eigen3::Eigen` 与 `OpenMP::OpenMP_CXX`。可对照 `src/prior_map_localization/CMakeLists.txt`。新建可执行目标 `btc_relocalization_node`，链接算法目标、`Threads::Threads` 与 ROS 消息依赖。不要把 FRICP 的实现源文件再编译进 BTC 包。
4. 将新程序安装到 `lib/btc_desc`，对应 `install(TARGETS btc_relocalization_node DESTINATION lib/${PROJECT_NAME})`。沿用 `launch`、`config` 目录的安装规则。`BUILD_TESTING` 下注册两个 gtest 目标，测试直接链接算法库。验收脚本从工作区源码路径运行。
5. 新 launch 固定节点名 `btc_relocalization_node`。依次加载参数文件、路径和显式命令行覆盖值。至少支持 `params_file`、`setting_path`、`btc_db_file`、`map_pcd_file`、`dry_run`、`method`。用 `ParameterValue(..., value_type=bool)` 和 `value_type=int` 处理 Foxy 的布尔及整数参数。不要用空字符串覆盖 YAML 中有效的路径。启动日志打印最终路径、方法、运行模式、库帧数、地图点数和门限。

## 6. 单次发布与下游交接

### 6.1 状态转换

| 状态 | 进入与动作 | 下一步 |
|---|---|---|
| `LOADING` | 检查输入，加载描述子库与地图，初始化队列 | 资源有效进入 `WAIT_INPUT`，错误则退出 |
| `WAIT_INPUT` | 等待同一时间线的有效输入。正式模式额外确认下游订阅已就绪 | 检测到已在定位则进入 `STANDBY`，否则开始 `SEARCHING` |
| `SEARCHING` | 限频提取 BTC，命中且过筛后提交候选 | 有合格 ICP 结果进入 `VERIFYING` |
| `VERIFYING` | 继续检索，维护一致性窗口 | 窗口过期退回搜索，验证通过进入 `READY` |
| `READY` | 发布 `~/verified_pose`。试跑模式继续滑窗观测。正式模式复查时效、下游与单次锁 | 合法时单次发布并进入 `WAIT_HANDOFF`，过期则重新搜索 |
| `WAIT_HANDOFF` | 不再提交计算，等待新的合法 `/localization` | 已观察到下游输出进入 `STANDBY`，超时进入 `HANDOFF_TIMEOUT` |
| `STANDBY` | 保留低频诊断，停止 BTC 和 ICP | 首版不自行重启全局定位 |
| `HANDOFF_TIMEOUT` | 告警并保留现场，继续被动观察迟到输出 | 迟到的合法输出可转入 `STANDBY`，不重复发送 |

### 6.2 正式模式的发布条件

- 使用可靠、易失的 QoS 发布 `/initialpose`，队列深度 1。试跑模式不创建正式发布器。输入端与现有 FAST-LIO 可靠发布器匹配，订阅队列保持有界。状态和验证结果使用可靠、易失 QoS。
- 用 `get_subscriptions_info_by_topic` 检查解析后的初值话题，核对目标端点的 `node_name()`、`node_namespace()` 和消息类型，并确保发布器已有匹配订阅。仅统计订阅数量会把 `ros2 topic echo` 或验收工具误判为定位节点。若图信息暂不可用，等待并报告原因。
- 定位节点开始等待后再收集用于正式交接的时间窗，避免其里程计队列中没有初值时刻的样本。目标订阅在交接前消失时，作废本轮结果，重新进入等待。若已收到同一时间线的有效定位，停止自动初始化。人工和自动初始化分开运行。
- 在串行状态机中检查 `dry_run == false`、`sent == false`、当前 epoch、时间新鲜度、下游就绪和一致性。先设置单次锁，随即发送一次。`PoseWithCovarianceStamped` 的姿态为归一化四元数，位置为米。现有下游只读取 `pose.pose`。如尚无标定协方差，可用可配置的保守对角先验并记录其来源。三轴位置标准差 `initial_position_std_m` 暂取 0.30 m，三轴姿态标准差 `initial_rotation_std_deg` 暂取 3°，以方差填入索引 `0,7,14,21,28,35`，角度先转为弧度。不得宣称这是 ICP 估计的真实协方差。
- 观测下游的 `/localization`，要求来源唯一且符合 `prior_node`，收到交接后的新消息、坐标系正确、位姿有限、消息时标不早于初始位姿。再检查 `map → camera_init → body` 的 TF 链。该信号可证实下游开始输出，不能证明地理位置正确或 ICP 已经纠正成功。
- 超时后检查 `prior_map_path`、里程计是否覆盖初值时刻、节点是否已接受其他来源和 TF 冲突。定位节点只在启动时调用 `wait_for_message`。需要重试时先停止本轮自动节点和定位节点，排除问题后重新启动。不要循环发送初值。

### 6.3 最小诊断数据

`~/status` 的绝对名称为 `/btc_relocalization_node/status`。在 `DiagnosticStatus.values` 中使用稳定的键名，令验收程序可以直接解析。未计算的指标保留空值或明确标为不可用，不能把失败写成零误差。

| 类别 | 建议字段 |
|---|---|
| 状态和原因 | `state, dry_run, epoch, reason, last_reject_reason, prior_ready, sent_count` |
| 本次结果 | `seq, stamp_ns, cand_id, btc_score, fitness, rmse_m, source, shift_m, shift_yaw_deg, consensus_size` |
| 持续计数 | `sync_count, btc_count, hit_count, icp_count, fallback_count, verified_count, dropped_stale, dropped_replaced` |
| 负载和时效 | `btc_ms, icp_ms, result_age_ms, pending_btc, pending_icp` |

对于被拒绝的结果，分别记录 `NO_MATCH`、`BTC_SCORE`、`ICP_ERROR`、`ICP_FALLBACK`、`ICP_QUALITY`、`STALE`、`INCONSISTENT` 或 `WAIT_SUBSCRIBER` 等原因。每次求解完成时额外输出一条结构化日志，包含 `epoch`、`seq`、各阶段耗时及拒绝原因。性能统计按去重后的任务记录计算，避免从 1 Hz 状态快照重复采样或遗漏慢任务。

## 7. 构建与隔离回放

本节的在线命令以第 4 至 6 节及第 8.2 节的测试工具已实现为前提。从干净终端构建，不必清空整个工作区。若项目已有非符号链接安装方式，保持原构建方式。

### 7.1 构建、单测、安装检查

```bash
cd /home/rex/project/unitree_go2
source /opt/ros/foxy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install \
  --packages-up-to btc_desc prior_map_localization fast_lio \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select btc_desc \
  --event-handlers console_direct+ --return-code-on-test-failure
colcon test-result --test-result-base build/btc_desc --verbose
ros2 pkg executables btc_desc
ros2 launch btc_desc btc_relocalization.launch.py --show-args
test -r "$(ros2 pkg prefix fast_lio)/share/fast_lio/config/mid360_localization.yaml"
git diff --check
```

逐条检查退出状态。三个 BTC 可执行文件应同时存在。若编译阶段找不到 Livox SDK2，按仓库根目录 README 的编译说明核对现有安装。不要通过修改原建图参数绕开缺少依赖的问题。

### 7.2 两轮回放共用的终端环境

每个终端先执行下列片段。示例域号 87 用于本机隔离回放，如已占用，所有终端统一更换为空闲域。只播放原始雷达与 IMU，避免回放历史 TF、里程计或初值。以下命令使用本机 Foxy 支持的选项。

```bash
cd /home/rex/project/unitree_go2
source /opt/ros/foxy/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 OMP_NUM_THREADS=2
export DB=/home/rex/data/go2/btc_input/map/btc_db.bin
export MAP="$PWD/src/FAST_LIO/PCD/map.pcd"
export BAG=/home/rex/data/go2/t1.db3
```

### 7.3 第一轮只观测

1. 终端 A 启动 FAST-LIO。通过 `ros2 param get` 或启动日志确认定位专用 YAML 生效，尤其是禁止写入地图分片。

```bash
ros2 launch fast_lio mapping.launch.py \
  config_file:=mid360_localization.yaml rviz:=false use_sim_time:=false
```

2. 终端 B 启动在线重定位的试跑模式。此轮不启动定位节点，`dry_run` 不能因缺少正式订阅者而停在等待状态。

```bash
ros2 launch btc_desc btc_relocalization.launch.py \
  btc_db_file:="$DB" map_pcd_file:="$MAP" dry_run:=true method:=5
```

3. 终端 C 启动第 8 节规定的验收工具。另开终端可执行 `ros2 topic echo /btc_relocalization_node/status` 或 `ros2 topic echo /btc_relocalization_node/verified_pose`。

```bash
python3 src/btc_desc/test/check_relocalization.py --mode dry --timeout-s 120
```

4. 等待 B 完成加载且 C 报告订阅就绪，终端 D 执行回放。

```bash
ros2 bag play "$BAG" --topics /livox/lidar /livox/imu
```

观察同步帧数、检索命中、ICP 回退、验证结果及等待原因。检查 `/initialpose` 实际收到 0 条消息。若无可靠验证结果，一律保留拒绝行为，按第 9 节排查。先停止本轮节点，再启动第二轮，防止回放时钟回跳和首次测试状态残留。

### 7.4 第二轮正式交接

1. 在相同隔离环境中，先用独立终端启动现有定位节点，等待“等待话题 '/initialpose' 上的有效初始位姿”日志。默认 `localization.yaml` 指向本次 `src/FAST_LIO/PCD/map.pcd`。如更换地图，同步更新定位节点与重定位节点的路径。

```bash
ros2 launch prior_map_localization localization.launch.py
```

2. 按第一轮终端 A 的命令重启 FAST-LIO。在终端 B 将在线节点切换为正式模式。

```bash
ros2 launch btc_desc btc_relocalization.launch.py \
  btc_db_file:="$DB" map_pcd_file:="$MAP" dry_run:=false method:=5
```

3. 终端 C 启动验收工具。确认终端 B 已加载资源、识别到目标订阅者，再执行终端 D 的同一条回放命令。

```bash
python3 src/btc_desc/test/check_relocalization.py --mode live --timeout-s 120
```

4. 用单独的终端检查输出。以下命令分别持续运行，可逐条按 Ctrl+C 结束。不要同时运行 `scripts/initialpose.sh`。

```bash
ros2 topic echo /initialpose --qos-reliability reliable --qos-durability volatile
ros2 topic echo /localization
ros2 run tf2_ros tf2_echo map camera_init
ros2 run tf2_ros tf2_echo camera_init body
```

`/initialpose` 只发送一次，临时观察者必须在回放前启动。若交接后才运行 `echo`，以验收工具在回放前建立的订阅记录为准。定位输出和 TF 需在回放仍有新数据时检查。

## 8. 测试与验收

### 8.1 自动化测试矩阵

| 编号 | 操作 | 必须观察到的结果 |
|---|---|---|
| T01 | 用相同配置、同一份 V2 库及相同的原始查询点，分别走离线 `no_pose=true, skip_near_num=0` 和新单帧接口 | 对冻结的无并列样本，命中标志、最佳候选一致，分数与矩阵在记录的浮点容差内。并列或非确定性差异需单独解释。 |
| T02 | 使用空点云、NaN、全零、稀疏角点、无平面数据、越界 ID、损坏库和地图加载失败样本 | 拒绝异常输入，无崩溃、无越界、无初始位姿。启动资源错误明确退出。 |
| T03 | 重复成功、失败、空描述子等查询，并把外部序号直接设到 65535、65536 及更大 | 数据库帧数、描述子总量、`history_binary_list_` 长度保持不变，库尾帧仍可匹配。额外长跑至少 30 分钟，记录 RSS、任务数与队列峰值，检查预热后是否持续增长。 |
| T04 | 构造非零平移和含 roll、pitch、yaw 的已知变换，输入 body 云，另造已知候选地图位姿 | 最终输出为已知 `T_map_body`。无重复外参、重复初值、误取逆或额外候选复合。 |
| T05 | 让云和里程计先后顺序互换、相差 1 ns、重复、丢帧、乱序、坐标系错误、回放重启 | 只处理同一时标的正确配对。缓存有界，旧 epoch 的在途结果不可发布。 |
| T06 | 注入 `relocalize=false`、`ok=false`、`ok=true/source=init`、非有限值和门限两侧的样本 | 只有通过所有检查且 `source=icp` 的结果进入一致性窗口。单帧高分不能触发发布。 |
| T07 | 固定 `D`，令三次 `O_i` 均明显不同，构造 `P_i=D·O_i`。再单独对其中一帧注入 1 m 平移或 10° 旋转误差 | 正例通过且取最新帧时标。两个反例都拒绝。重复时间戳不重复计数，过期结果不能凑够票数。 |
| T08 | 模拟 ICP 耗时超过输入间隔，再延迟到超过时效上限，测试退出与重启 | 每个等待槽深度至多 1，新旧帧不串用，过期结果丢弃，退出无悬挂线程。 |
| T09 | 正式模式仅启动验收工具，缺少定位节点。再分别模拟目标迟到、已有有效定位、交接后无反馈 | 旁观者不能触发发送，已有定位时不抢占。交接后无反馈只告警，整轮发送至多一次。 |
| T10 | 两轮真实回放后，单独测试旧建库/查询及人工初始化 | 离线入口可用。人工初始化在自动节点关闭时仍工作。产物写入临时目录，不覆盖原库、地图和历史结果。 |

### 8.2 验收工具实现约定

`test/check_relocalization.py` 用 `rclpy` 实现，接收模式参数 `--mode`（`dry` 或 `live`）、超时参数 `--timeout-s` 和可选的 `--report` JSON 目标路径。终端输出简明统计，默认将详细报告写到新建临时目录，打印路径。工具纯订阅，不向被测节点发布任何消息。

- 同时观察 `/cloud_registered_body`、`/Odometry`、`/btc_relocalization_node/status`、`/btc_relocalization_node/verified_pose`、`/initialpose`、`/localization` 和 `/tf`。只保留时间戳、位姿与必要统计，避免保存整段点云。以单调时钟管理超时。从首次收到原始输入或同步数据起计回放时长，另设启动等待上限，避免无输入永远挂起。
- **试跑通过**需要同步、BTC、ICP 和至少一条可用的 `verified_pose`，且正式消息计数和 `sent_count` 均为 0。若没有可信命中，报告“未验证自动初始化”，不可将零误发等同于功能通过。
- **交接通过**需要整个观察期内恰好一条 `/initialpose`。其时标同时出现于点云和里程计，且与相应 `verified_pose` 的时标、位置和旋转一致。允许消息跨话题乱序，按时标离线汇总比较，四元数允许正负号等价。
- 交接后收到至少 3 个严格递增时标的 `/localization`，观察到 `map → camera_init` 和 `camera_init → body` 两条变换。以同一时标的 TF 验证 `T_map_body = T_map_camera_init · T_camera_init_body`。对每个时标使用收齐后的最终值，建议数值比对容差为平移 1 mm、旋转 0.01°，该容差只检验不同输出的计算一致性。缺样或同一时标有冲突时保留证据并判为待复核。
- 观察 `STANDBY` 后的计数，确认不再发起新查询或 ICP。不能收到一条初值就立即结束检查。记录额外发布、超时、异常节点退出及拒绝原因。通过返回 0，失败或证据不足返回非零。
- 报告至少包括版本和参数、每阶段帧数、首次命中和首次交接延迟、回退次数、BTC/ICP 耗时 P50 与 P90、最大积压、稳定期内存和首个错误。性能分位数从逐任务日志汇总，可由执行者并入报告。记录墙钟耗时与传感器时间跨度，分开呈现。

**精度验收另做。** 用未参与建库的多段采集分别覆盖静止启动、运动启动、重复走廊、局部遮挡和地图外场景。按独立参考或人工核对的已知地点统计位置误差、姿态误差、首次定位时间、误初始化和拒绝次数。没有独立真值时，只能报告链路是否跑通、几何一致性与耗时。地图外或歧义场景应保持未初始化。发现错误交接时暂停正式模式，保留样本并回到试跑。

## 9. 已有实测、调参与排错

### 9.1 现有离线基线

在本机 WSL2、`OMP_NUM_THREADS=2` 条件下，从 `t1.db3` 的 739 帧原始雷达云中自首帧起每 10 帧抽 1 帧，得到 74 帧。使用现有 `ros2bag_extract` 的 XYZ 解析和无效点过滤，无距离裁剪。查询 `config_outdoor.yaml` 对应的 Go2 库，`no_pose=true`、`skip_near_num=0`。两次查询均命中 32 帧，平均查询耗时约 5.8 ms。对命中帧使用同一份 `map.pcd` 精配准。

| 配准方式 | 平均耗时 | P50 | P90 | 采用 ICP 解 | 回退 BTC 初值 |
|---|---:|---:|---:|---:|---:|
| 方法 5，鲁棒点到面 RPPL | 582 ms | 602 ms | 668 ms | 29/32 | 3/32 |
| 方法 4，普通点到面 PPL | 469 ms | 464 ms | 512 ms | 30/32 | 2/32 |

两种方法在原有宽松门限下均有 32 个 `ok=true`，其中包括回退。该测量使用离线原始 lidar 系点云，未经过本方案的 body 系同步、多帧验证或真实交接。在线首版采用方法 5，若改为方法 4，在相同输入与门限下对照耗时、误初始化和拒绝率。不得将上表命中数当作在线准确率或实时性保证。

### 9.2 复现离线对照组

在改动 BTC 源码前执行一次，改动后用新的临时目录重复。先在同一终端执行第 2.2 节设置路径，并确认当前安装空间已有 `ros2bag_extract`、`btc_desc`、`fast_robust_icp`。该流程只处理文件，不启动 FAST-LIO 或定位节点。保留输出目录供 T01 比对。

```bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 OMP_NUM_THREADS=2
export RUN_DIR="$(mktemp -d /tmp/go2-btc-reference.XXXXXXXX)"
test -n "$RUN_DIR" && test -d "$RUN_DIR" || exit 1
export ROS_LOG_DIR="$RUN_DIR/log"
python3 -B - <<'PY'
import os
from pathlib import Path
from ros2bag_extract.bag_reader import BagReader
from ros2bag_extract.extract import _filter_points
from ros2bag_extract.pcd_io import write_pcd
from ros2bag_extract.point_cloud2 import parse_point_cloud2
root = Path(os.environ["RUN_DIR"])
pcds = root / "velodyne"
pcds.mkdir()
with BagReader(os.environ["BAG"]) as bag, (root / "stamps.csv").open("w") as f:
    f.write("query_id,raw_index,stamp_ns\n")
    for i, (_, blob) in enumerate(bag.iter_messages("/livox/lidar")):
        if i % 10:
            continue
        cloud = parse_point_cloud2(blob)
        write_pcd(pcds / f"{i//10:06d}.pcd", _filter_points(cloud.xyz, 0.0))
        f.write(f"{i//10},{i},{cloud.stamp_ns}\n")
PY
ros2 run btc_desc btc_desc_query_node --ros-args \
  -p "setting_path:=$BTC_CFG" -p "btc_db_file:=$DB" \
  -p "query_pcds_dir:=$RUN_DIR/velodyne" -p no_pose:=true -p skip_near_num:=0 \
  -p "output_csv:=$RUN_DIR/loop.csv"
for method in 5 4; do
  ros2 run fast_robust_icp fricp_reloc_node --ros-args \
    -p "loop_csv:=$RUN_DIR/loop.csv" -p "map_pcd_file:=$MAP" \
    -p "query_pcd_dir:=$RUN_DIR/velodyne" -p "method:=$method" \
    -p csv_mode:=absolute -p verbose:=false -p save_transforms:=false \
    -p "output_csv:=$RUN_DIR/reloc_$method.csv"
done
printf '对照结果目录 %s\n' "$RUN_DIR"
```

按 `query_id` 关联 `stamps.csv`、`loop.csv` 和两份 `reloc_*.csv`。ICP 的 `ms` 列用于单帧耗时，`source` 用于统计回退。该组使用批处理默认门限。线上体坐标系点云的验证另走第 7 节，应按传感器时标和场景片段比较，不能要求它逐帧复现原始雷达云的分数。

### 9.3 排错顺序

| 现象 | 优先检查 |
|---|---|
| 没有 body 云或无法同步 | 核对实际安装的定位专用配置、两个发布开关、话题类型、QoS、两路原始纳秒时标及 frame_id。 |
| BTC 几乎不命中 | 核对地图是否覆盖该区、数据库路径、提取参数、点密度、`skip_near_num`、临时查询 ID 和当前帧平面云。检查运动中时标。 |
| BTC 命中但 ICP 经常回退 | 查看 `note` 和解算前后内点率、修正量、局部子图点数。先核对坐标和地图来源，再调裁剪范围。 |
| 单帧结果好但不通过一致性 | 查看 `O_i` 与 `P_i` 的时标及每对残差，检查时间跳变和重复结构。不要直接降低票数。 |
| 已有初值但无定位 | 确认目标节点在等待初值、先验地图可读、初值时刻有里程计、世界云仍在发布。检查是否遇到零时标或错误地图帧。 |
| 运行积压或内存持续上升 | 分开统计 BTC、裁图、法向估计、ICP 和评估耗时。核对工作槽、历史容器、线程数以及是否重复建图。 |

## 10. 第二阶段与交付记录

首版通过后，再设计失定位恢复。现有定位节点进入 `spin` 后已结束初值等待，重复发布 `/initialpose` 不能实现恢复。建议在 `prior_map_localization` 增加明确的跟踪质量状态和带返回结果的重初始化服务。

1. 区分无新数据、匹配质量持续下降和单次纠正失败。用连续失败计数、数据新鲜度及冷却时间控制何时重新搜索。不能仅凭 `/localization` 仍在发布判断跟踪健康。
2. 恢复时保证 FAST-LIO 局部里程计连续，在新 epoch 重新执行 BTC、ICP 和一致性检查。服务请求包含时标、地图系 body 位姿和请求编号。定位端按对应里程计原子更新 `T_map_odom`，清理旧任务并返回接受或拒绝原因。
3. 单独验证重复请求、过期请求、重置与旧纠正任务并发、服务超时及恢复后 TF 唯一性。完成这些验证后再开放自动恢复。

**切回人工模式**　停止自动重定位节点并重启定位节点。等 FAST-LIO 输入就绪后，复制 `scripts/initialpose.sh` 中的命令，把示例位姿替换为实际已知位姿。使用零时标时保持机器人静止。保留原建库数据和脚本。

**执行者最终交付**　列出改动文件与启动入口，附构建和单测结果、两轮回放报告、样本与地图版本。逐项列明通过、失败、尚未验证的内容，以及阻塞原因和未确认的精度边界。
