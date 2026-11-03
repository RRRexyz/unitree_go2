# 机器人基于先验地图的重定位与持续跟踪定位

## 实现功能

在有机器人对某场景的先验扫描数据的情况下，计算并存储各子地图的BTC描述子。当将机器人再次置于该场景中任意位置，根据当前的扫描数据进行回环检测，再进行快速鲁棒ICP获取较为准确的初始位姿，并基于该初值进行持续定位。

## 运行环境

- 操作系统：Ubuntu 20.04
- 中间件：ROS 2 Foxy（构建工具 `colcon`，包类型 `ament_cmake`）
- 第三方库：PCL、OpenCV、Eigen、Ceres、TBB

## 编译

安装依赖（Ubuntu 20.04 + ROS 2 Foxy）：

```bash
sudo apt install libpcl-dev libopencv-dev libeigen3-dev libceres-dev libtbb-dev
```

在仓库根目录（`src/` 的上一层）编译：

```bash
source /opt/ros/foxy/setup.bash
colcon build --packages-select btc_desc
source install/setup.bash
```

## 运行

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

### 数据集目录约定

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

### 节点参数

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
