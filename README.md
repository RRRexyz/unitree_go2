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
    ├── pose.txt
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
| `query_pose_file` | string | `""` | 待查询位姿文件 |
| `output_csv` | string | `""` | 回环结果 CSV，留空时放在 `query_pose_file` 同目录的 `loop_result.csv` |

## 内存检测

`src/btc_desc/scripts/sanitizer.sh` 封装了 ASan/UBSan 的开关和运行环境，用法见 [docs/内存检测使用说明.md](src/btc_desc/docs/内存检测使用说明.md)。
