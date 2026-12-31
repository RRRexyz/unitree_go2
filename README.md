# Go2 离线建图、建库与在线重定位

在同一场景中，先用一段 MID360 录包生成 FAST-LIO 先验地图和 BTC 描述子库。在线运行时，系统用新一段雷达和 IMU 数据完成重定位，并持续输出机器人在 `map` 坐标系下的位姿。

## 环境与编译

运行环境为 Ubuntu 20.04（可用 WSL 2）和 ROS 2 Foxy，需要 `colcon`、rosbag2 和 RViz 2。工作区包含 `livox_ros_driver2`、`fast_lio`、`ros2bag_extract`、`btc_desc`、`fast_robust_icp` 和 `prior_map_localization`。

安装基础依赖。

```bash
sudo apt install libpcl-dev libopencv-dev libeigen3-dev libceres-dev libtbb-dev \
  libapr1-dev qtbase5-dev python3-numpy python3-yaml
```

`livox_ros_driver2` 依赖单独安装的 Livox SDK2。在工作区外下载并编译 SDK，默认安装到 `/usr/local`。[Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2)

```bash
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2
mkdir -p build && cd build
cmake .. && make -j"$(nproc)"
sudo make install
ls /usr/local/lib/liblivox_lidar_sdk_shared.so /usr/local/include/livox_lidar_def.h
```

回到仓库根目录编译工作区。驱动源码已放在 `src/livox_ros_driver2`，`colcon` 会按依赖顺序构建。

```bash
source /opt/ros/foxy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

以下命令均从仓库根目录的 Bash 终端执行。新终端先加载 Foxy 环境，启动脚本会自行加载 `install/setup.bash`。

## 离线建图与建库

### 1. 准备建图录包

示例将建图包放在 `~/data/go2/map.db3`。`mid360.yaml` 和 `mid360_localization.yaml` 使用 `preprocess.lidar_type: 4`，因此建图和重定位的录包都需要含有 `/livox/lidar`（`sensor_msgs/msg/PointCloud2`）和 `/livox/imu`（`sensor_msgs/msg/Imu`）。

实机采集时，在两个终端分别运行 `bash scripts/show_lidar.sh` 和 `bash scripts/record_lidar.sh`。前者启动 MID360 并预览 `PointCloud2`，后者录制点云和 IMU。停止录包后，将生成的 `.db3` 放到上面的建图包路径。WSL 2 镜像网络、防火墙和雷达 IP 的配置见 [MID360 网络配置](src/livox_ros_driver2/docs/mid360-network-setup.md)。

### 2. 回放建图并录制里程计

在三个终端依次启动，等 FAST-LIO 和录包节点就绪后再回放。

1. `bash scripts/1-mapping.sh` 启动 FAST-LIO，加载 `mid360.yaml` 并打开 RViz。
2. `bash scripts/3-record.sh` 将 `/Odometry` 录到 `~/data/go2/lio_map/`。录包输出需要是新目录。
3. `bash scripts/2-play.sh` 回放 `~/data/go2/map.db3`。

回放结束后按 `Ctrl+C` 正常停止录包和 FAST-LIO。FAST-LIO 在 `src/FAST_LIO/PCD/` 中分批写出 `scans_1.pcd` 等文件，退出时如有剩余点，会写入 `scans.pcd`。重新建图前先归档上一轮的 PCD 分片和地图，合图时仅使用本轮分片。

### 3. 提取点云和位姿，生成 BTC 库

[`scripts/4-extract.sh`](scripts/4-extract.sh) 提取逐帧点云和位姿，[`scripts/5-btc_makedb.sh`](scripts/5-btc_makedb.sh) 生成描述子库。这两个脚本使用 `/home/rex/data/go2`。其他机器可用以下等价命令，按实际目录设置 `go2_data_dir`。

```bash
source install/setup.bash
go2_data_dir="$HOME/data/go2"
ros2 run ros2bag_extract extract \
  --bag "$go2_data_dir/map.db3" --odom-bag "$go2_data_dir/lio_map" \
  --out "$go2_data_dir/btc_input" --name map
ros2 launch btc_desc btc_desc_get.launch.py data_root:="$go2_data_dir/btc_input"
```

`extract` 按时间戳匹配雷达帧与 `/Odometry`，应用雷达到 IMU 的外参，再将 `velodyne/000000.pcd` 等点云与 `pose.txt` 写到 `btc_input/map/`。默认采用 MID360 标称外参，匹配时间差超过 30 ms 的雷达帧会被丢弃。自定义外参可通过 `--extrinsic` 指定。[提取工具说明](src/ros2bag_extract/README.md)

`btc_desc_get.launch.py` 读取 `data_root` 下的 `map/` 序列，输出 `btc_input/map/btc_db.bin`。已有数据库需要重建时，在建库命令末尾加 `force_rebuild:=true`。

### 4. 合并先验地图

`bash scripts/6-merge.sh` 将本轮编号分片和 `scans.pcd` 合并，以 0.2 米体素下采样，输出 `src/FAST_LIO/PCD/map.pcd`。如果本轮只有编号分片，用下面的命令合并。

```bash
source install/setup.bash
ros2 run fast_lio merge_pcd src/FAST_LIO/PCD --voxel-size 0.2
```

合图输出需要是新文件。已有 `map.pcd` 时，可先归档旧地图。

## 在线重定位与持续定位

### 1. 准备在线输入

| 默认路径 | 来源 |
| --- | --- |
| `src/FAST_LIO/PCD/map.pcd` | 离线合并的先验点云地图 |
| `data/go2/btc_db.bin` | 从 `~/data/go2/btc_input/map/btc_db.bin` 复制的 BTC 描述子库 |
| `data/go2/t2.db3` | 同一场景的重定位录包，用于回放验证 |

用同一次 FAST-LIO 建图生成的地图和 BTC 库，使两者共享同一坐标系。下面的命令把建库产物放到在线脚本读取的位置。

```bash
mkdir -p data/go2
cp "$HOME/data/go2/btc_input/map/btc_db.bin" data/go2/btc_db.bin
```

使用其他路径时，更新 BTC 重定位配置中的 `btc_db_file` 和 `map_pcd_file`，并将持续定位配置中的 `prior_map_path` 指向同一份地图。[BTC 重定位配置](src/btc_desc/config/relocalization_t1.yaml) · [持续定位配置](src/prior_map_localization/config/localization.yaml)

### 2. 按顺序启动

每步使用一个终端。[`scripts/relocalization_env.bash`](scripts/relocalization_env.bash) 为各脚本设置 `ROS_LOCALHOST_ONLY=1` 和默认 `ROS_DOMAIN_ID=87`。若覆盖 `ROS_DOMAIN_ID`，所有在线节点、数据源和检查终端都要使用同一个值。

| 顺序 | 命令 | 作用 |
| --- | --- | --- |
| 1 | `bash 1-prior_relocalization.sh` | 持续定位节点等待 `/initialpose`，初始化后融合里程计与先验地图并发布 `/localization`。 |
| 2 | `bash 2-lio_relocalization.sh` | FAST-LIO 加载 `mid360_localization.yaml`，发布 `/Odometry`、`/cloud_registered` 和 `/cloud_registered_body`。 |
| 3 | `bash 3-btc_relocalization.sh` | 同步体坐标系点云与里程计，检索 BTC 库，用鲁棒点到面 ICP 精配准，多帧一致后发布 `/initialpose`。 |
| 4（可选） | `bash 4-rviz_relocalization.sh` | 在 `map` 坐标系中显示先验地图、当前扫描和定位结果。 |
| 5 | `bash 5-play_relocalization.sh` | 前面的节点就绪后，回放 `data/go2/t2.db3` 中的 `/livox/lidar` 和 `/livox/imu`。 |

使用实机作为在线输入时，第 5 步改为 `ROS_DOMAIN_ID=87 bash scripts/show_lidar.sh`，域 ID 与前面的终端保持一致。

### 3. 确认定位结果

另开终端执行 `source scripts/relocalization_env.bash`，再用 `ros2 topic echo /btc_relocalization_node/status` 查看诊断。BTC 节点确认交接后会进入 `STANDBY`，诊断中的 `reason` 为 `HANDOFF_CONFIRMED`。用 `ros2 topic echo /localization` 查看 `map` 坐标系下的持续位姿，也可在 RViz 中观察当前扫描与先验地图是否对齐。

## 相关文档

- [BTC 点云与位姿文件规范](src/btc_desc/docs/输入数据最小规范.md)
- [快速鲁棒 ICP 的文件、话题及批处理模式](src/fast_robust_icp/README.md)
- [BTC 回环结果与 ICP 批处理的接入方式](src/fast_robust_icp/docs/BTC回环精配准接入.md)
- [BTC 内存检测](src/btc_desc/docs/内存检测使用说明.md)
