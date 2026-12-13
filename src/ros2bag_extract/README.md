# ros2bag_extract

从 ROS 2 sqlite3 bag 里提取 BTC 回环检测所需的输入数据：**PCD 点云 + pose.txt 位姿**；
另外提供 `export` 子命令，按帧导出**时间对齐的点云 + 图像**。
不依赖 `rosbag2_py`，也不需要 bag 目录里的 `metadata.yaml`，直接读 `.db3`。

`extract`、`quicktest` 和 `export` 都会自动识别 `livox_ros_driver2/msg/CustomMsg`
和 `sensor_msgs/msg/PointCloud2`。两种点云都用 `header.stamp` 对齐时间。
如果话题名是 `/livox/lidar`，原命令可以直接使用。其他话题用 `--lidar-topic` 指定。

`PointCloud2` 需要 `x`、`y`、`z` 三个数值标量字段。程序按字段偏移、字节序、
点和行的步长读取坐标，按行展开多行点云，输出 float32 XYZ。强度、线号和逐点时间等
附加字段不会写入 PCD。

## 提取内容

输出目录与 `btc_desc` 的 launch 约定一致：

```
<out>/
└── <name>/
    ├── velodyne/
    │   ├── 000000.pcd      # lidar 系原始点云，binary PCD，x y z
    │   └── ...
    └── pose.txt            # 每行：time x y z qx qy qz qw
```

- 位姿是 **T_world←lidar**：取 bag 里最近的 odom，用 `T_w_l = T_w_i · T_i_l` 补上
  lidar 到 IMU 的外参（`--extrinsic` 指向 `campus.yaml`，或 FAST-LIO 的
  `extrinsic_R/extrinsic_T`；官方 `config/mid360.yaml` 那种嵌在
  `/**/mapping: ros__parameters:` 下的写法可以直接读，外参块在 yaml 哪一层都能找到，
  但一个文件里出现多处外参会报错让你挑一个）。
- 不给 `--extrinsic` 时按 **MID360 典型值**处理（抄自 FAST-LIO2 的 `config/mid360.yaml`）：
  `extrinsic_T = [-0.011, -0.02329, 0.04412]`、`extrinsic_R = I`，含义同样是
  `p_imu = R·p_lidar + T`，和 FAST-LIO 的 `p_global = rot_i·(offset_R_L_I·p + offset_T_L_I) + pos_i`
  同向，可直接代入、不用取反。这组值对应 mid360 内置 IMU，且 FAST-LIO 那边如果开了
  `extrinsic_est_en`，实际用的是在线估计值，和典型值有厘米级偏差。
- `pose.txt` 的 time 列是雷达帧 header stamp（秒）；位姿本身来自扫描结束时刻的 odom。
- 点云按帧序号连续命名，**PCD 数与 pose 行数严格相等**（`btc_desc_get` 的循环长度取
  `pose_list.size()`，缺 PCD 会读失败跳过、导致帧号错位）。
- 过滤：非有限值、精确 (0,0,0) 的无效点默认丢弃；`--max-range` 可选裁剪。
- 找不到 30 ms 内 odom 的帧整帧丢弃（PCD 和位姿一起丢），结束时汇总告警。

## 编译

```bash
cd ~/project/unitree_go2
colcon build --packages-select ros2bag_extract
source install/setup.bash
```

## 用法

### 1. 完整提取一个序列

```bash
ros2 run ros2bag_extract extract \
  --bag /home/rex/data/campus/campus1.db3 \
  --odom-bag /home/rex/data/campus/lio_campus1 \
  --extrinsic /home/rex/data/campus/campus.yaml
```

默认输出到 `<bag 所在目录>/btc_input/<序列名>/`，序列名取 bag 文件名（`campus1`）。
旧版报错后留下的空输出目录可直接复用。如果目录里已有文件，默认停止以免覆盖。
`--odom-bag` 可以给 bag 目录，也可以给另一个 `.db3`；不传时默认与 `--bag` 相同。
`--extrinsic` 也可以直接指向 FAST-LIO 的 `config/mid360.yaml`；完全不给时用 MID360 典型值
（`T=[-0.011, -0.02329, 0.04412]`、`R=I`），启动日志里会打印实际用的值。

### 2. 快捷测试：前半建库、后半查询

```bash
ros2 run ros2bag_extract quicktest \
  --bag /home/rex/data/campus/campus1.db3 \
  --odom-bag /home/rex/data/campus/lio_campus1 \
  --extrinsic /home/rex/data/campus/campus.yaml \
  --out /home/rex/data/campus/btc_input
```

输出（`--split 0.5` 为默认值，即前一半建库、后一半查询）：

```
<out>/campus1/{velodyne,pose.txt}          # 建库序列
<out>/campus1_query/{velodyne,pose.txt}    # 查询序列（pose.txt 是 GT，供评估用）
```

结束时打印后续命令，按提示执行即可：

```bash
ros2 launch btc_desc btc_desc_get.launch.py data_root:=<out>
mkdir -p <out>/campus1_db && cp <out>/campus1/btc_db.bin <out>/campus1_db/
ros2 launch btc_desc btc_desc_query.launch.py data_root:=<out> no_pose:=true
```

查询序列没有实时位姿（重定位粗匹配场景），所以用 `no_pose:=true`：查询节点会忽略
`campus1_query/pose.txt`，按 PCD 序号造恒等位姿，输出的 `tx ty tz yaw` 就是查询帧在
map 系下的位姿；`campus1_query/pose.txt` 只作为真值用来评估。

quicktest 切的是同一条序列，查询帧号接在库尾之后，靠默认的 `skip_near_num`（算法参数文件里是 100）
过滤掉切分点两侧的相邻帧，避免自匹配。**不同时间轴的重定位**（查询和地图不是同一次采集）没有这个约束，
需要加 `skip_near_num:=0`，否则库尾 100 帧永远进不了候选。

### 3. 导出时间对齐的点云与图像

```bash
ros2 run ros2bag_extract export \
  --bag /home/rex/data/campus/campus2.db3 \
  --out /home/rex/data/campus/frame_export \
  --every-n 1
```

输出：

```
<out>/
└── <name>/
    ├── velodyne/000000.pcd     # 与 extract 相同的 binary PCD（x y z）
    ├── image/000000.jpg        # CompressedImage 里的原始 JPEG 字节
    └── index.csv               # index,lidar_stamp,image_stamp,dt_ms,points
```

- 以点云帧为准：`--every-n` 每隔 N 个**原始点云帧**取一帧，再给这一帧找时间最近的图像。
- 时间差超过 `--sync-tol`（默认 30 ms）的点云帧整对丢弃；点云和图像共用同一个递增序号。
- 不解码、不转码：直接把 `CompressedImage.data` 里的 JPEG 落盘，避免二次有损；campus2 的相机是
  2592×1944、约 1.9 MB/帧，全量导出 3811 帧大约 7.2 GB。
- `index.csv` 记录了两路时间戳和实际时间差，可以直接抽查对齐质量。

campus2 实测：相机帧间隔 100 ms（抖动约 ±10 ms），时间戳整体比雷达**晚约 23 ms**；
30 ms 容差能配上 89.7% 的雷达帧，50 ms 能配上 99.8%。想少丢帧可以 `--sync-tol 0.05`。

## 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--bag` | 必填 | `.db3` 文件或含单个 `.db3` 的目录 |
| `--lidar-topic` | `/livox/lidar` | 点云话题，自动识别 `livox_ros_driver2/msg/CustomMsg` 或 `sensor_msgs/msg/PointCloud2` |
| `--odom-bag` | 与 `--bag` 相同 | 里程计所在 bag |
| `--odom-topic` | `/Odometry` | 里程计话题，类型必须是 `nav_msgs/msg/Odometry` |
| `--extrinsic` | 空 | lidar→IMU 外参 yaml；不给则用 MID360 典型外参（`T=[-0.011, -0.02329, 0.04412]`，`R=I`） |
| `--sync-tol` | `0.03` | 点云与 odom 的最大时间差（秒），超过丢帧 |
| `--every-n` | `1` | 每 N 帧取一帧 |
| `--min-dist` | `0.0` | 相邻保留帧的最小位移（米），0 不限制 |
| `--max-range` | `0.0` | 只保留该距离内的点（米），0 不裁剪 |
| `--max-frames` | `0` | 最多处理 N 帧（调试用），0 全部 |
| `--out` | `<bag 目录>/btc_input` | 输出根目录 |
| `--name` | bag 文件名 | 序列名 |
| `--force` | 关 | 目标目录已存在时删除重建 |
| `--split` | `0.5` | quicktest 专用：前多少比例用于建库 |

`export` 复用上面的 `--bag`、`--lidar-topic`、`--every-n`、`--max-range`、`--max-frames`、
`--out`、`--name`、`--force`（默认输出目录是 `<bag 目录>/frame_export`），另外两个参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--image-topic` | `/camera/image/compressed` | 图像话题，类型必须是 `sensor_msgs/msg/CompressedImage`（JPEG 编码） |
| `--sync-tol` | `0.03` | 点云与图像的最大时间差（秒），超过丢帧 |

## 在 campus1 上的实测

- 全量提取：3496 帧雷达 → 3477 帧输出（19 帧因 30 ms 内没有 odom 丢弃），点云约 0.91 GB，耗时 30 s。
- `btc_desc_get`：1738 帧建库，350242 个 BTC，16 s；`btc_desc_query`：1739 帧查询，7.3 ms/帧，15 s。
- 这条序列**没有真正的三维重访**：末端只是回到起点正下方（z≈-31.6 m）的车库，与起点楼层不是同一个地方。
  因此 quicktest 的 `loop_result.csv` 里，切分点相邻的帧（帧号差小于 `skip_near_num`）被有意过滤，
  其余命中多是停车库相似结构造成的误匹配（平移偏差约 37 m），不是真实回环。
- 想评估匹配精度，建议做 leave-one-out：把库里的若干帧当查询帧跑一遍，与 `pose.txt` 对照。
  实测 30 帧里 19 帧命中，命中的多数平移误差 < 0.5 m，但得分只有 0.3–0.8（单帧点云平面少），
  个别相似结构会匹配错（误差 2–4 m）。也就是说 **score 只能当粗筛门限**，最终位姿还要靠 ICP 精配准复核。

## 限制

- 点云应在 lidar 坐标系下。提取时保持输入坐标，不做坐标系转换或运动补偿。
- `export` 的图像只支持 `CompressedImage` 且必须是 JPEG 编码（直接落盘原始字节，不解码）。
  5 MP 相机约 1.9 MB/帧，全量导出会比点云大一个量级。
- 每个 bag 只支持单个 `.db3`；多分片请先合并。
- 位姿时标用 header stamp（不用 storage timestamp），bag 需要记录正确的 ROS 时间。
- 点数较多时体积也大：Livox Avia 每帧约 22k 点，全帧提取 350 s 的包约 0.9 GB。
