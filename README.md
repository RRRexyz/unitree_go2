# 机器人基于先验地图的重定位与持续跟踪定位

## 实现功能

在有机器人对某场景的先验扫描数据的情况下，计算并存储各子地图的BTC描述子。当将机器人再次置于该场景中任意位置，根据当前的扫描数据进行回环检测，再进行快速鲁棒ICP获取较为准确的初始位姿，并基于该初值进行持续定位。

## 运行环境

- 操作系统：Ubuntu 20.04
- 中间件：ROS 2 Foxy（构建工具 `colcon`，包类型 `ament_cmake`）
- 第三方库：PCL、OpenCV、Eigen、Ceres、TBB
- 外部依赖：Livox SDK2（不属于 ROS 包，也不在仓库内，需要**手动编译并安装到系统**，见下方[编译](#编译)一节）
- 工作区内的功能包：
  - `btc_desc`：BTC 描述子建库与回环查询（一次性批处理节点）
  - `fast_robust_icp`：快速鲁棒 ICP 配准，为回环结果求较准的初始位姿（参数全部经 `ros2 launch` 传入，支持 `.ply` / `.obj` / `.pcd` 输入）；批量模式 `fricp_reloc_node` 直接读回环 CSV、逐帧输出位姿
  - `FAST_LIO`：激光惯性里程计（FAST-LIO 的 ROS 2 版本），依赖 `livox_ros_driver2`
  - `livox_ros_driver2`：Livox 雷达 ROS 2 驱动，提供 `FAST_LIO` 使用的 `CustomMsg` 消息类型

## 编译

### 1. 安装基础依赖

安装依赖（Ubuntu 20.04 + ROS 2 Foxy）：

```bash
sudo apt install libpcl-dev libopencv-dev libeigen3-dev libceres-dev libtbb-dev
```

### 2. 手动编译安装 Livox SDK2

`livox_ros_driver2` 依赖 Livox 官方 C++ SDK（[Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2)）。它不是 ROS 包，也没有随本仓库提供，需要**外部手动下载、编译并安装**到系统（默认安装到 `/usr/local`）：

```bash
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2
mkdir -p build && cd build
cmake .. && make -j"$(nproc)"
sudo make install
```

安装完成后确认以下两个文件存在（`livox_ros_driver2` 的 CMake 会直接到 `/usr/local` 下查找它们，缺一会编译失败）：

```bash
ls /usr/local/lib/liblivox_lidar_sdk_static.a /usr/local/include/livox_lidar_def.h
```

> SDK2 只需安装一次；如果之后重装或升级了 Livox SDK2，需要重新编译 `livox_ros_driver2` 和 `fast_lio`。

### 3. 编译工作区

`livox_ros_driver2` 的源码已经放在 `src/livox_ros_driver2`，和 `btc_desc`、`FAST_LIO` 一起用 `colcon` 编译即可，不需要再单独安装驱动：

```bash
source /opt/ros/foxy/setup.bash
cd <仓库根目录>   # src/ 的上一层
colcon build
source install/setup.bash
```

如果只想编译 FAST-LIO（`colcon` 会自动先编译它依赖的 `livox_ros_driver2`）：

```bash
colcon build --packages-up-to fast_lio
```

> 不要单独执行 `colcon build --packages-select fast_lio`：此时工作区还没有 `livox_ros_driver2` 的安装前缀，CMake 的 `find_package(livox_ros_driver2 REQUIRED)` 会失败。

## 运行

### FAST-LIO 建图

先启动 Livox 驱动（以 MID360 为例），再启动 FAST-LIO：

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
ros2 launch fast_lio mapping.launch.py
```

`mapping.launch.py` 默认加载 `config/mid360.yaml`，可用 `config_file:=avia.yaml` 切换雷达型号（可选 `avia`、`horizon`、`mid360`、`ouster64`、`velodyne`），加 `rviz:=false` 可关闭 RViz。

建图结束并加载工作区环境后，可以用 0.2 米体素合并 `scans_1.pcd`、`scans_2.pcd` 等分片，缩小地图文件。

```bash
ros2 run fast_lio merge_pcd src/FAST_LIO/PCD --include-tail --voxel-size 0.2
```

本次建图也生成了 `scans.pcd` 时，用 `--include-tail` 一起合并。体素边长越大，地图通常越小。下采样时，每个体素保留最先读到的有效点及其原始字段，跳过坐标包含 `NaN` 或无穷值的点。`--voxel-size` 默认是 `0`，用于全量合并。

省略输出路径时，地图保存为输入目录下的 `merged_map.pcd`。可以用第二个位置参数或 ROS 2 的 `output_file` 参数指定其他输出路径。输出路径需指向新文件。

```bash
ros2 run fast_lio merge_pcd --ros-args \
  -p input_dir:=src/FAST_LIO/PCD \
  -p include_tail:=true -p voxel_size:=0.2
```

### BTC 描述子建库与回环查询

两个节点都是一次性批处理：跑完提取/查询就自己退出，不需要 `spin`，也不会订阅或发布任何话题。

建库（把先验地图的点云逐帧提取成 BTC 描述子数据库）：

```bash
ros2 launch btc_desc btc_desc_get.launch.py
```

回环查询（加载上一步的数据库，对新的扫描序列检索回环并写出 CSV）：

```bash
ros2 launch btc_desc btc_desc_query.launch.py
```

如果查询帧没有位姿（把查询节点当重定位粗匹配用），加 `no_pose:=true`：帧数按点云序号推导、一律用恒等位姿，
输出 CSV 里的位姿就是查询帧在 map 系下的位姿（详见 [docs/输入数据最小规范.md](src/btc_desc/docs/输入数据最小规范.md) 第 4 节）：

```bash
ros2 launch btc_desc btc_desc_query.launch.py data_root:=/path/to/btc_input no_pose:=true
```

跨序列重定位（查询帧和建库不共享时间轴）时再加 `skip_near_num:=0`：查询帧号接在库尾之后，默认的帧号差过滤
会把库尾 100 帧挡在候选之外，置 0 关掉这个过滤（参数默认 −1，表示沿用算法参数文件里的值）：

```bash
ros2 launch btc_desc btc_desc_query.launch.py data_root:=/path/to/btc_input no_pose:=true skip_near_num:=0
```

两个 launch 都用 `data_root` 指定数据集根目录，默认 `/home/rex/project/rosbag_extract/btc_input`：

```bash
ros2 launch btc_desc btc_desc_get.launch.py data_root:=/path/to/btc_input
ros2 launch btc_desc btc_desc_get.launch.py data_root:=/path/to/btc_input force_rebuild:=true
```

也可以直接跑节点（`-r __ns:=/` 之类按需加，这里只是最短形式）：

```bash
ros2 run btc_desc btc_desc_get_node --ros-args \
  -p setting_path:=/path/to/config/config_outdoor.yaml \
  -p pcds_dir:=/path/to/campus1/velodyne \
  -p pose_file:=/path/to/campus1/pose.txt \
  -p btc_db_file:=/path/to/campus1/btc_db.bin
```

#### 从 rosbag2 数据包生成输入数据

`ros2bag_extract` 从 ROS 2 db3 包中自动识别 Livox `CustomMsg` 和 `sensor_msgs/msg/PointCloud2`。输出的 PCD 帧与 `pose.txt` 逐帧对齐，位姿来自 FAST-LIO 的 `/Odometry`，并乘上雷达-IMU 外参。

```bash
# 全序列抽取，输出 <out>/<name>/{velodyne/000000.pcd …, pose.txt}
ros2 run ros2bag_extract extract --bag /path/to/campus1.db3 \
  --odom-bag /path/to/lio_campus1 --extrinsic /path/to/campus.yaml \
  --out /path/to/btc_input

# 快捷测试：前一半帧建库、后一半帧做查询，跑完打印上面两条 launch 命令
ros2 run ros2bag_extract quicktest --bag /path/to/campus1.db3 \
  --odom-bag /path/to/lio_campus1 --extrinsic /path/to/campus.yaml \
  --out /path/to/btc_input
```

里程计取时间最近的 sample，超过 30 ms（`--sync-tol`）的雷达帧直接丢弃，因此输出帧数可能少于包里的雷达帧数；
`--every-n` 抽样、`--min-dist` 按移动距离抽稀。参数和输出格式详见 [src/ros2bag_extract/README.md](src/ros2bag_extract/README.md)。

另外 `export` 子命令导出时间对齐的点云和相机图像（JPEG 原样落盘，不解码），用于多传感器数据：

```bash
ros2 run ros2bag_extract export --bag /path/to/campus2.db3 \
  --out /path/to/frame_export --every-n 2
# 输出 <out>/<name>/{velodyne/000000.pcd, image/000000.jpg, index.csv}
```

#### 数据集目录约定

`data_root` 下的结构（对应 `data/btc_input` 的样例组织）：

```text
<data_root>/
├── campus1/                 # 建图序列
│   ├── velodyne/000000.pcd …
│   ├── pose.txt
│   └── btc_db.bin           # btc_desc_get 生成
├── campus1_db/btc_db.bin    # 建好的库，供 query 读取
└── campus1_query/           # 待查询序列
    ├── velodyne/000000.pcd …
    ├── pose.txt             # no_pose:=true 时可省略
    └── loop_result.csv      # btc_desc_query 生成
```

数据格式（PCD 头、位姿 8 列与坐标系约定）见 [docs/输入数据最小规范.md](src/btc_desc/docs/输入数据最小规范.md)。

#### 节点参数

`btc_desc_get_node`：

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `setting_path` | string | `""` | 算法参数 YAML（`config/config_outdoor.yaml` 或 `config_indoor.yaml`） |
| `pcds_dir` | string | `""` | 建图序列点云目录，帧名为 `%06d.pcd` |
| `pose_file` | string | `""` | 建图序列位姿文件 |
| `btc_db_file` | string | `""` | 描述子数据库输出路径，留空时放在 `pose_file` 同目录的 `btc_db.bin` |
| `force_rebuild` | bool | `false` | 数据库已存在时是否丢弃重新提取 |
| `cloud_overlap_thr` | double | `0.5` | 历史遗留参数，当前代码未使用 |

`btc_desc_query_node`：

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `setting_path` | string | `""` | 算法参数 YAML |
| `btc_db_file` | string | `""` | 要加载的描述子数据库 |
| `query_pcds_dir` | string | `""` | 待查询点云目录 |
| `query_pose_file` | string | `""` | 待查询位姿文件，`no_pose` 为 true 时忽略 |
| `no_pose` | bool | `true` | 按点云最大序号推导帧数，用恒等位姿查询，CSV 的平移和四元数给出查询帧在 map 系下的粗位姿 |
| `skip_near_num` | int | `-1` | 候选过滤的帧号间隔，`-1` 表示沿用算法参数文件；跨序列重定位时置 `0` 关掉过滤（否则库尾 100 帧永远进不了候选） |
| `output_csv` | string | `""` | 回环结果 CSV，留空时放在 `query_pose_file` 同目录的 `loop_result.csv`；`no_pose` 下放在 `query_pcds_dir` 的上一级 |

### 快速鲁棒 ICP 配准

BTC 给出回环候选和粗位姿，`fast_robust_icp` 用局部点云对齐精化该位姿。本包把上游 Fast-Robust-ICP 的命令行程序封装成 ROS 2 节点。通用节点的文件与话题模式由 `source_file` 和 `target_file` 决定。[Fast-Robust-ICP](https://github.com/yaoyx689/Fast-Robust-ICP)

文件模式（读两帧点云、配准一次，把结果写到 `out_dir`）：

```bash
ros2 launch fast_robust_icp fricp.launch.py \
  source_file:=$(ros2 pkg prefix fast_robust_icp)/share/fast_robust_icp/data/source.ply \
  target_file:=$(ros2 pkg prefix fast_robust_icp)/share/fast_robust_icp/data/target.ply \
  out_dir:=/tmp/fricp_out
```

跑完写出 `m3trans.txt`（4×4 变换，源点云 → 目标点云）和 `m3reg_pc.ply`（对齐后的源点云）。

输入格式支持 `.ply` / `.obj` / `.pcd`：PCD 的 `ascii`、`binary`、`binary_compressed`（含 LZF 解压）都能读，解析器是包内自研的、不依赖 PCL；法向字段 `normal_x/nx`、颜色字段打包 `rgb` 或分开的 `r/g/b` 都会保留，其它字段忽略。输出点云格式跟随输入源点云——`.pcd` 输入写 `m3reg_pc.pcd`（二进制 PCD），`.ply` / `.obj` 输入写 `m3reg_pc.ply`。

话题模式（订阅两路 `PointCloud2`，`std_srvs/Trigger` 服务触发配准，结果发布到 `~/registered_cloud` 与 `~/transform`）：

```bash
ros2 launch fast_robust_icp fricp.launch.py   # 默认订阅 /fricp/source、/fricp/target
ros2 service call /fricp_node/register std_srvs/srv/Trigger "{}"
```

默认 `method:=3`（鲁棒 ICP）；`method:=0`～`7` 可切换 ICP、AA-ICP、FICP、RICP、点到面 ICP、鲁棒点到面 ICP、SparseICP、Sparse 点到面，其中点到面（4/5/7）要求目标点云带法向。常用参数还有 `max_icp`、`stop`、`center_align`、`use_init`+`init_trans_file`、`out_dir`、`auto_register`。完整参数表、接口说明以及和上游实现的差异见 [src/fast_robust_icp/README.md](src/fast_robust_icp/README.md)，`ros2 launch fast_robust_icp fricp.launch.py --show-args` 也能直接列出全部参数。

重定位批处理用 `fricp_reloc_node`。先用上面的 BTC 查询生成带完整四元数的 `loop_result.csv`，再逐帧对齐到先验地图的局部子图。节点输出 `reloc_result.csv`（位姿、内点率、修正量、来源），也可以保存每帧的 4×4 变换。

```bash
ros2 launch fast_robust_icp fricp_reloc.launch.py \
  loop_csv:=/home/rex/data/campus/btc_input/campus1_query/loop_result.csv \
  map_pcd_dir:=/home/rex/data/campus/btc_input/campus1/velodyne \
  map_pose_file:=/home/rex/data/campus/btc_input/campus1/pose.txt \
  query_pcd_dir:=/home/rex/data/campus/btc_input/campus1_query/velodyne \
  output_csv:=/home/rex/data/campus/btc_input/campus1_query/reloc_result.csv \
  out_trans_dir:=/home/rex/data/campus/btc_input/campus1_query/reloc_trans \
  save_transforms:=true
```

批量模式直接从完整 BTC 位姿开始配准。`method:=5` 为默认的鲁棒点到面 ICP，`method:=4` 为普通点到面 ICP。[接入数据流](src/fast_robust_icp/docs/BTC回环精配准接入.md) · [校园实验与评价局限](src/fast_robust_icp/docs/精度评估与局限.md)

## 内存检测

`src/btc_desc/scripts/sanitizer.sh` 封装了 ASan/UBSan 的开关和运行环境，用法见 [docs/内存检测使用说明.md](src/btc_desc/docs/内存检测使用说明.md)。
