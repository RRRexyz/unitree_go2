# BTC 回环精配准接入

`fricp_reloc_node` 从 BTC 的完整六自由度位姿直接在局部地图上做精配准。`method:=5` 选择鲁棒点到面 ICP（RPPL，默认），`method:=4` 选择普通点到面 ICP。两种方法使用相同的初值、局部地图和质量门限。[校园实验](精度评估与局限.md)

## 数据流与坐标系

```mermaid
flowchart LR
    bag["Livox 点云 bag"] --> extract["ros2bag_extract"]
    odom["FAST-LIO /Odometry"] --> extract
    ext["雷达至 IMU 外参"] --> extract
    extract --> map["建库段 PCD + pose.txt"]
    extract --> query["查询段原始 PCD"]
    map --> build["btc_desc_get"]
    build --> db["btc_db.bin"]
    db --> btc["btc_desc_query"]
    query --> btc
    btc --> loop["loop_result.csv"]
    map -->|按帧拼接| reloc["fricp_reloc_node"]
    global["FAST-LIO2 全局 PCD"] -->|直接加载| reloc
    query --> reloc
    loop --> reloc
    reloc --> result["reloc_result.csv + 可选 4×4 矩阵"]
```

下文 `T_A←B` 表示将 B 系坐标变换到 A 系，平移用米。地图坐标系沿用建库段 FAST-LIO 的世界系。

1. `ros2bag_extract` 按点云时间戳找最近的里程计样本，默认容差为 30 ms。它将外参右乘到里程计位姿，得到 `T_map←lidar = T_map←imu · T_imu←lidar`。输出的 `pose.txt` 每行是 `timestamp x y z qx qy qz qw`，行序对应同编号的雷达系 PCD。校园数据的建库段在 `campus1`，查询段在 `campus1_query`。[提取工具文档](../../ros2bag_extract/README.md)
2. `btc_desc_get_node` 先用建库位姿把扫描变换到地图系，再建立 BTC 描述子库。以 `no_pose:=true` 查询时，BTC 在原始雷达系点云上生成描述子，输出将该点云变换到地图系的粗位姿。CSV 的 `query_id` 对应查询目录下的 `%06d.pcd`，`cand_id` 是命中的库帧编号。[BTC 输入规范](../../btc_desc/docs/输入数据最小规范.md)
3. 精配准启动时加载 map 系下的全局 PCD，或按建库位姿拼接地图。两条入口都默认用 0.3 m 体素降采样后建立 KD-tree。每条命中用 BTC 初值的平移裁取局部地图并估计法向。将查询雷达系中 20 m 内的源点按初值 `T_BTC` 变换到地图系，从单位增量开始配准，得到 `T_map←lidar = ΔT_icp · T_BTC`。[配准实现](../src/relocalization.cpp)
4. ICP 相对 BTC 初值的修正默认限于 xy 合量 1 m、z 方向 1 m、航向 3°。超限或内点率比初值下降超过 0.01 时保留初值。最终位姿根据全局体素图上的内点率和截尾 RMSE 判定是否达标，默认要求 0.3 m 内点率至少 0.25，距离最小 70% 点的截尾 RMSE 至多 0.60 m。[结果与参数](../README.md#重定位精配准fricp_reloc_node)

## 回环 CSV 格式

查询节点的 `loop_result.csv` 包含平移与完整四元数。平移单位为米，`yaw` 为诊断用的航向角，单位为度。

```csv
query_id,cand_id,score,tx,ty,tz,yaw,qx,qy,qz,qw
```

- 精配准使用归一化后的四元数构造旋转。缺少四元数列、分量无效或模长过小时，节点会报告所在行。
- 默认 `csv_mode:=absolute` 直接使用 `T_map←lidar`，适用于 `no_pose:=true` 的 BTC 输出。
- `csv_mode:=compose` 适用于已知是 `T_cand←query` 的外部回环文件，初值为 `T_map←cand · T_cand←query`，其中 `cand_id` 必须与建库序列的位姿行对应。
- `no_pose:=false` 时 BTC 先用查询位姿把点云送入查询世界系，CSV 表示 `T_map←query_world`。此类结果要用于原始 PCD 精配准，应先计算 `T_map←lidar = T_map←query_world · T_query_world←lidar`，然后按绝对位姿格式输入。

## 校园数据运行示例

以下命令从工作区根目录执行，复用现有的校园描述子库，并将本次结果写到临时目录。重新抽帧和建库的命令见 [项目 README](../../../README.md)。

```bash
source /opt/ros/foxy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install \
  --packages-select btc_desc fast_robust_icp --executor sequential
source install/setup.bash

CAMPUS_ROOT=/home/rex/data/campus/btc_input
FRICP_RUN=$(mktemp -d /tmp/campus-fricp.XXXXXX)
BTC_CONFIG="$(ros2 pkg prefix btc_desc)/share/btc_desc/config/config_outdoor.yaml"

ros2 run btc_desc btc_desc_query_node --ros-args \
  -p "setting_path:=$BTC_CONFIG" \
  -p "btc_db_file:=$CAMPUS_ROOT/campus1_db/btc_db.bin" \
  -p "query_pcds_dir:=$CAMPUS_ROOT/campus1_query/velodyne" \
  -p no_pose:=true -p skip_near_num:=-1 \
  -p "output_csv:=$FRICP_RUN/loop_result.csv"

OMP_NUM_THREADS=2 ros2 launch fast_robust_icp fricp_reloc.launch.py \
  "loop_csv:=$FRICP_RUN/loop_result.csv" \
  "map_pcd_dir:=$CAMPUS_ROOT/campus1/velodyne" \
  "map_pose_file:=$CAMPUS_ROOT/campus1/pose.txt" \
  "query_pcd_dir:=$CAMPUS_ROOT/campus1_query/velodyne" \
  "output_csv:=$FRICP_RUN/reloc_result.csv" \
  "out_trans_dir:=$FRICP_RUN/reloc_trans" save_transforms:=true
```

`skip_near_num:=-1` 沿用配置文件里的时间邻近过滤。建库与查询来自独立采集序列时，使用 `skip_near_num:=0`。运行普通点到面方案时，在精配准命令中追加 `method:=4`，并为 `output_csv` 和 `out_trans_dir` 指定单独的路径。

## 使用全局 PCD

`map_pcd_file` 指定地图坐标系下的全局 PCD，坐标单位为米，须与 BTC 粗位姿共用坐标系。例如，使用同次 FAST-LIO2 建图导出的 PCD 和 `/Odometry` 生成的 BTC 建库位姿。

```bash
OMP_NUM_THREADS=2 ros2 launch fast_robust_icp fricp_reloc.launch.py \
  "loop_csv:=$FRICP_RUN/loop_result.csv" \
  "map_pcd_file:=/path/to/scans.pcd" \
  "query_pcd_dir:=$CAMPUS_ROOT/campus1_query/velodyne" \
  "output_csv:=$FRICP_RUN/reloc_from_global.csv"
```

默认 `csv_mode:=absolute` 直接使用 BTC 的地图系位姿，先验地图只需提供 `map_pcd_file`。同时设置文件和目录时优先使用文件。省略 `map_pcd_file` 时，由 `map_pcd_dir` 和 `map_pose_file` 按帧拼接。使用 `csv_mode:=compose` 时，两条入口都需要 `map_pose_file` 提供与 `cand_id` 对应的建库位姿。

## 位姿输出与下游交接

每个有结果的查询帧输出一行，`x,y,z,qx,qy,qz,qw` 是最终的 `T_map←lidar`。启用 `save_transforms` 后，`%06dtrans.txt` 保存同一变换。

| 字段 | 含义 |
|---|---|
| `ok` | 最终位姿是否通过内点率与截尾 RMSE 门限。未达标时也会输出诊断位姿 |
| `source` | `icp` 为采用 ICP 解，`init` 为 ICP 修正被拒绝或求解失败时保留 BTC 初值 |

下游若需要 IMU 或车体位姿，应按外参定义转换。令 `T_imu←lidar` 为 campus.yaml 里的雷达到 IMU 外参，则 `T_map←imu(t) = T_map←lidar(t) · inverse(T_imu←lidar)`。若下游接收 `T_map←odom`，应用同一采集时刻的里程计计算 `T_map←odom = T_map←imu(t) · inverse(T_odom←imu(t))`。批处理结果中的 `query_id` 对应扫描编号。若已导出查询 `pose.txt`，可按该编号取时间戳。在线初始化流程见 [接入 FAST_LIO_LOCALIZATION 的初始化方案](接入FAST_LIO_LOCALIZATION.md)。
