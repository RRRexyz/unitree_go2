# fast_robust_icp

快速鲁棒 ICP（Fast-Robust-ICP）的 ROS 2 封装。核心算法来自
[Fast-Robust-ICP](https://github.com/yaoyx689/Fast-Robust-ICP)（作者 Yao Yuxuan），
本包只做工程化改造：

- 算法头文件放进 `include/fast_robust_icp/`，与 ROS 解耦的核心逻辑编译成静态库
  `fast_robust_icp_core`，可被其它节点直接 `#include "fast_robust_icp/registration.h"` 复用；
- 原来的命令行程序 `FRICP` 换成 ROS 2 节点 `fricp_node`，**参数全部通过 `ros2 launch` /
  `--ros-args -p` 传入**，不再依赖 `argc/argv`；
- 新增话题/服务接口，可以在线接收两帧点云后按需触发配准；
- 输入支持 `.ply` / `.obj` / `.pcd`（PCD 的 ascii、binary、binary_compressed 都能读，
  解析器是包内自研的，不依赖 PCL）；
- 新增 `fricp_reloc_node`：把 btc_desc 的回环检测结果（`loop_result.csv`）逐帧精配准，
  对每个查询帧输出精确位姿（详见 [重定位精配准](#重定位精配准fricp_reloc_node)）；
- 输出（`m<method>trans.txt` 与对齐后的点云）与上游保持相同格式，点云格式**跟随输入**：
  `.pcd` 输入写 `m<method>reg_pc.pcd`，`.ply` / `.obj` 输入写 `m<method>reg_pc.ply`；
  `data/` 里保留了上游的样例点云和参考结果 `data/res/m3trans.txt`。

## 运行环境

- Ubuntu 20.04 + ROS 2 Foxy（`ament_cmake`）
- 依赖：`rclcpp`、`sensor_msgs`、`geometry_msgs`、`std_srvs`、Eigen3、OpenMP
- 不需要 PCL：`sensor_msgs/PointCloud2` 的读写是手写的（支持 FLOAT32 / FLOAT64 的 x/y/z 字段），
  PCD 文件也是自研解析器（`pcd_io.h`），没有引入 PCL 依赖

## 编译

```bash
source /opt/ros/foxy/setup.bash
cd <仓库根目录>          # src/ 的上一层
colcon build --packages-select fast_robust_icp
source install/setup.bash
```

## 运行

节点有两种工作方式，由 `source_file` / `target_file` 是否给出**自动判定**，不需要额外开关。

### 1. 文件模式：读两个点云文件，配准一次

```bash
ros2 launch fast_robust_icp fricp.launch.py \
  source_file:=$(ros2 pkg prefix fast_robust_icp)/share/fast_robust_icp/data/source.ply \
  target_file:=$(ros2 pkg prefix fast_robust_icp)/share/fast_robust_icp/data/target.ply \
  out_dir:=/tmp/fricp_out
```

跑完会打印结果变换，并在 `out_dir` 下写出：

- `m<method>trans.txt`：4×4 变换矩阵（源点云 → 目标点云，原始坐标单位，行主序，Eigen 默认精度）；
- `m<method>reg_pc.ply`：配准后的源点云（ASCII PLY，带旋转后的法向、颜色原样透传）；
  如果 `source_file` 是 `.pcd`，这一项改为 `m<method>reg_pc.pcd`（二进制 PCD）。

默认 `exit_after_run:=true`，输出并等待 `shutdown_delay` 秒（默认 1 s，够 rviz 之类收到
transient_local 结果）后节点自己退出；`exit_after_run:=false` 则保持常驻。

`out_dir` 留空则不落盘，只在终端打印变换（也可以按需发布到话题，见下）。

### 2. 话题模式：订阅两帧点云，服务触发配准

```bash
ros2 launch fast_robust_icp fricp.launch.py
# 另开终端，两路点云就绪后触发一次配准
ros2 service call /fricp_node/register std_srvs/srv/Trigger "{}"
```

- 订阅 `source_topic`（默认 `/fricp/source`）与 `target_topic`（默认 `/fricp/target`）；
- 服务 `~/register`（`std_srvs/Trigger`）触发一次配准，响应的 `message` 里给出方法、迭代次数、
  耗时和平移量；
- 结果发布到 `registered_topic`（默认 `~/registered_cloud`，`PointCloud2`）与
  `transform_topic`（默认 `~/transform`，`TransformStamped`），QoS 为
  `reliable + transient_local`，后启动的订阅者也能拿到最近一次结果；
- `auto_register:=true` 时每收到一帧 source 就自动与最新的 target 配准一次（上一帧还没算完则跳过）。

### 换算法、改参数

```bash
# 点到面 ICP
ros2 launch fast_robust_icp fricp.launch.py method:=4
# 收紧收敛阈值、限制迭代次数
ros2 launch fast_robust_icp fricp.launch.py max_icp:=50 stop:=1e-6
# 用已有位姿做初值
ros2 launch fast_robust_icp fricp.launch.py use_init:=true init_trans_file:=/tmp/init.txt
```

所有 launch 参数都带中文说明，可以随时查看：

```bash
ros2 launch fast_robust_icp fricp.launch.py --show-args
```

## 重定位精配准（fricp_reloc_node）

`fricp_node` 是"给它两帧点云、它配一次"的通用节点；`fricp_reloc_node` 是给重定位链路
专门做的批处理节点：读 btc_desc 的回环结果，对每个查询帧做一次局部精配准，输出位姿。

> 关于精度：本节点的内点率提升主要来自"初值邻域网格细化"，FRICP 只在小部分帧上起作用；
> 当前输出的精度是 **0.2~0.5 m 量级**（受种子网格步长限制），不是厘米级。
> 完整消融、独立评估口径与已知局限见 [docs/精度评估与局限.md](docs/精度评估与局限.md)。

### 输入约定

与 `btc_desc` 的数据集约定一致（`<data_root>` 下的三件套）：

```text
<data_root>/campus1/velodyne/000000.pcd ...   建库序列的原始单帧点云（雷达系）
<data_root>/campus1/pose.txt                  建库序列位姿（每行 x y z qx qy qz qw，可带时间戳列）
<data_root>/campus1_query/velodyne/000000.pcd ...  查询序列的原始单帧点云
<data_root>/campus1_query/loop_result.csv      btc_desc_query 的输出
```

`loop_result.csv` 的列是 `query_id,cand_id,score,tx,ty,tz,yaw`。在 `no_pose:=true`
（把查询当粗匹配）下，`tx ty tz yaw` 就是 **T_map<-lidar 的绝对位姿**（米 / 度），
这也是 `csv_mode:=absolute`（默认）的语义；如果回环是按"查询帧到候选帧"的相对位姿语义
生成的，用 `csv_mode:=compose` 与候选帧位姿复合。

### 运行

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

等价于直接 `ros2 run fast_robust_icp fricp_reloc_node --ros-args -p loop_csv:=...`。
先验地图只在启动时建一次（体素降采样 + 全局 KD-tree），之后每帧只在自己的局部子图上配准。

### 每帧做了什么

1. **建先验地图**：把建库序列每帧点云按 `pose.txt` 变到 map 系，按 `voxel_leaf`
   （默认 0.3 m）体素降采样，整图建一棵 KD-tree（本仓库数据 1746 帧 → 约 103 万点，
   建图 6~8 s）；
2. **裁局部子图**：以回环初值为中心裁半径 `submap_radius` 的地图点，用 `normal_k`
   邻域 PCA 现估法向（原始 PCD 只有 xyz，没有法向字段）；
3. **初值邻域细化（种子搜索）**：在初值邻域做小范围 4 自由度搜索（`seed_xy` / `seed_z` /
   `seed_yaw_deg`，默认 ±1.5 m / ±1.5 m / ±6°），用局部子图上的内点率挑最好的起点。
   回环粗位姿的误差主要就在 z（三角化对高度不敏感）和几度航向，实测这一步能把内点率
   从 0.2 量级提到 0.6~0.9——这也是当前精度的主要来源，同时它的网格步长（xy 0.5 m /
   z 0.25 m / yaw 2°）就是当前精度的下界。原理、伪代码与参数见
   [docs/邻域网格细化.md](docs/邻域网格细化.md)；
4. **精配准**：从该起点跑 `method`（默认 5=RPPL，鲁棒点到面）配准，
   但**只允许小幅修正**（`max_refine_shift_xy` / `max_refine_shift_z` /
   `max_refine_yaw_deg`，默认 1 m / 1 m / 3°）：超过就保留第 3 步的结果。
   这一步是必要的——校园/园区这类长直街道、同型楼房很容易让 ICP 沿一条"谷"滑出十几米，
   残差反而更小；
5. **判定与限幅**：用内点率（`fitness`）+ 截尾 RMSE（`rmse`）对全局地图打分，
   与门限 `accept_fitness` / `accept_rmse` 比较得到 `ok`；整体相对初值的修正量若超过
   `max_shift_xy` / `max_shift_z` / `max_shift_yaw_deg`，或内点率反而变差
   （`keep_init_if_worse`），退回初值并在 `note` 里写明原因。注意这两个指标只用于
   "在同一个初值附近挑更好的解"，**不能当绝对精度**（见下面的实测与调参建议）。

同一查询帧有多条回环时，逐条试、按内点率最优取一条（`max_candidates` 限制条数）。

### 输出

`output_csv` 每帧一行，列含义：

| 列 | 说明 |
| --- | --- |
| `query_id` / `cand_id` / `score` | 回环检测原始信息，便于对照 |
| `ok` | 1=达标（内点率与 RMSE 都过门限），0=未达标（仍输出位姿，谨慎使用） |
| `x` `y` `z` | 精配准后的 T_map<-lidar 平移（米） |
| `qx` `qy` `qz` `qw` | 旋转四元数（统一 w≥0） |
| `yaw_deg` | 航向角（度） |
| `fitness` / `rmse` | 内点率 / 截尾 RMSE（米），对全局先验地图计算 |
| `iterations` / `ms` | ICP 迭代次数 / 这一帧总耗时（毫秒，含建子图与估法向） |
| `fallback` | 是否用了多假设兜底（默认关） |
| `shift_m` / `shift_yaw_deg` | 相对回环初值的总修正量（米 / 度） |
| `fitness_init` / `rmse_init` | 回环初值本身的同口径得分（判断精配准有没有真的变好） |
| `fitness_seed` / `rmse_seed` | 邻域细化结果的得分（没采纳种子时与 `fitness_init` 相同） |
| `fitness_solved` / `rmse_solved` | ICP 自己给出的解的得分（限幅回退前，诊断滑走程度用） |
| `seed` | 1=采用了邻域细化结果 |
| `source` | 最终位姿来源：`icp` / `seed` / `init`（回退初值） |

> `fitness` 只说明位姿落在某个高覆盖的盆地里，**不代表精度**（相距 4.44 m 的两个解可以打平），
> 验收请用 [docs/精度评估与局限.md](docs/精度评估与局限.md) 里的独立口径。

`save_transforms:=true` 时，`out_trans_dir` 下还会写每帧的 4×4 变换
`<query_id 6 位>trans.txt`（行主序，与包内其它 `m<method>trans.txt` 一致）。

### 参数

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `loop_csv` | string | `""` | 回环结果 CSV（必填） |
| `map_pcd_dir` | string | `""` | 先验地图 PCD 目录（必填） |
| `map_pose_file` | string | `""` | 建库序列 pose.txt（必填） |
| `query_pcd_dir` | string | `""` | 查询帧 PCD 目录（必填） |
| `output_csv` | string | `""` | 结果 CSV（必填） |
| `out_trans_dir` | string | `""` | 每帧变换 txt 输出目录 |
| `save_transforms` | bool | `false` | 是否写每帧变换 txt |
| `csv_mode` | string | `absolute` | `absolute` / `compose`，回环位姿语义 |
| `voxel_leaf` | double | `0.3` | 先验地图体素边长（米） |
| `submap_radius` | double | `20.0` | 局部子图半径（米） |
| `submap_z_half` | double | `20.0` | 局部子图 z 半高（米） |
| `source_radius` | double | `20.0` | 查询帧裁剪半径（米），建议不高于 `submap_radius` |
| `normal_k` | int | `10` | 法向估计的邻域点数 |
| `method` | int | `5` | 配准方法编号，见[配准方法](#配准方法) |
| `max_icp` | int | `50` | 最大迭代次数 |
| `stop` | double | `1e-5` | 收敛阈值 |
| `anderson_m` / `nu_begin_k` / `nu_end_k` / `nu_alpha` / `sparse_p` | | 同上表 | 鲁棒核与 Anderson 参数 |
| `center_align` | bool | `true` | 是否去均值 |
| `print_energy` | bool | `false` | 是否打印能量 |
| `verbose` | bool | `true` | 是否打印建图信息与分阶段耗时 |
| `eval_inlier_dist` | double | `0.3` | 内点判定距离（米） |
| `eval_trim_ratio` | double | `0.7` | 算 RMSE 时只用最近的比例点 |
| `accept_fitness` | double | `0.25` | 内点率门限 |
| `accept_rmse` | double | `0.60` | 截尾 RMSE 门限（米） |
| `max_shift_xy` / `max_shift_z` / `max_shift_yaw_deg` | double | `8.0` / `4.0` / `25.0` | 相对初值的总修正量上限，超限退回初值 |
| `keep_init_if_worse` | bool | `true` | 内点率反而变差时退回初值 |
| `refine_seed` | bool | `true` | 是否做初值邻域细化 |
| `seed_xy` / `seed_xy_step` | double | `1.5` / `0.5` | 邻域搜索 xy 幅度 / 步长（米） |
| `seed_z` / `seed_z_step` | double | `1.5` / `0.25` | 邻域搜索 z 幅度 / 步长（米） |
| `seed_yaw_deg` / `seed_yaw_step` | double | `6.0` / `2.0` | 邻域搜索航向幅度 / 步长（度） |
| `seed_points` | int | `1500` | 邻域打分用的查询点数（降采样） |
| `seed_min_gain` | double | `0.01` | 种子内点率比初值高出多少才采纳 |
| `max_refine_shift_xy` / `max_refine_shift_z` / `max_refine_yaw_deg` | double | `1.0` / `1.0` / `3.0` | ICP 相对起点的修正量上限 |
| `enable_fallback` | bool | `false` | 更大范围的多假设兜底（±3 m / ±2 m / ±15°，很慢） |
| `fallback_xy` / `fallback_z` / `fallback_yaw_deg` / `fallback_keep` | | `3.0` / `2.0` / `15.0` / `2` | 兜底搜索参数 |
| `max_queries` | int | `0` | 最多处理多少帧，0=全部（调试用） |
| `max_candidates` | int | `4` | 每帧最多试几条回环，0=不限 |

### 实测与调参建议

在 campus1（1746 帧建库、40 条回环）上实测：39 条达标，达标帧平均内点率 0.82、截尾 RMSE
0.10~0.16 m，相对回环初值的修正量 0.3~1.9 m，单帧约 3.5 s（含建子图、估法向、邻域细化、
ICP），建图 6~8 s。

但不要把这个指标当成精度：消融显示内点率从初值 0.253 提到 0.799 里，**+0.52 来自邻域网格
细化，FRICP 只贡献 +0.02**（40 条里只有 4 条是它给出的解）；而且两个相距 4.44 m 的解内点率
也能打平（0.613 vs 0.598）。换用独立口径（静止段 34 帧的位姿抖动）量，当前输出精度是
**0.2~0.5 m 量级**，瓶颈是种子网格步长（xy 0.5 m / z 0.25 m / yaw 2°）。完整的消融表、
评估方法与已知局限见 [docs/精度评估与局限.md](docs/精度评估与局限.md)。

调参时值得注意的几点：

- **回环初值本身通常已经不错**（与候选帧位姿相差中位 0.9 m），精配准要做的是"小幅纠正"
  而不是"重新搜索"。所以 `max_refine_shift_*` 不要放宽：放宽就等于允许它滑到重复结构上
  —— 实验里把限幅放到 30 m，40 帧全被挪了约 4.5 m，内点率反而还好看；
- **z 是最常见的系统误差**：回环的 z 来自三角化，实测普遍偏低 0.3~0.6 m，`seed_z`
  保持 ≥1 m 让邻域细化能纠回来；但当前输出常比初值高 0.5 m，与"候选帧 z≈0"的线索矛盾，
  尚未定论，用前建议拿独立数据核一遍；
- `accept_fitness` 建议按"地图覆盖率"来定：只被单侧视角覆盖的区域（园区边缘）
  内点率天然只有 0.2~0.3，这时用 `fitness_solved`、`source`、`shift_m` 一起看比只看 `ok` 更可靠；
- 纯点到点方法（3=RICP）在这类稀疏单帧点云上很容易被"面"上的对应带偏，
  默认用 5=RPPL（点到面 + Welsch 鲁棒核）；
- 想要更快的批量跑，把 `seed_xy_step` / `seed_yaw_step` 放宽（如 1.0 / 4.0）
  或减小 `seed_points`；但这会直接抬高量化误差（步长就是当前精度的下界）。

## 点云格式

| 格式 | 读取 | 写出 | 说明 |
| --- | --- | --- | --- |
| `.ply` | ✅ | ✅ | 复用上游 `io_pc.h`，只支持 ASCII PLY（与上游一致；binary PLY 请先转成 PCD 或 ASCII PLY） |
| `.obj` | ✅ | ❌ | 复用上游 `io_pc.h`，只读；输出点云仍写 PLY |
| `.pcd` | ✅ | ✅ | 自研解析器，支持 `ascii` / `binary` / `binary_compressed` |

PCD 的字段约定（与 PCL `PointXYZINormal` 之类常见写法兼容）：

- `x` / `y` / `z`：必须是单分量的 `FLOAT32` 或 `FLOAT64`；
- 法向：`normal_x` / `normal_y` / `normal_z`，或 `nx` / `ny` / `nz`（都没有时按"无法向"处理，
  此时点到面方法 `method:=4/5/7` 会报错）；
- 颜色：打包字段 `rgb` / `rgba`（`FLOAT32`，按位取 R/G/B），或分开的 `r` / `g` / `b`；
- 其它字段（`intensity`、`curvature`、`t`、`label` …）直接忽略，不影响配准；
- NaN / Inf 的点会被跳过。

输出点云格式跟随输入源点云的扩展名：`.pcd` 输入写二进制 PCD（`x y z` + 有法向时
`normal_x normal_y normal_z` + 有颜色时 `rgb`），其它输入写 ASCII PLY。这样接到 FAST_LIO
之类直接存 PCD 的流程里时，输出不需要再做格式转换。

用 PCD 跑的例子（和 `data/` 里的样例是同一份点云）：

```bash
ros2 launch fast_robust_icp fricp.launch.py \
  source_file:=/path/to/source.pcd \
  target_file:=/path/to/target.pcd \
  out_dir:=/tmp/fricp_pcd   # 得到 m3trans.txt + m3reg_pc.pcd
```

## 配准方法

`method` 参数（也可以用 `method` 名字，但 launch 里统一用编号）：

| 编号 | 名称 | 说明 | 需要目标法向 |
| --- | --- | --- | --- |
| 0 | ICP | 经典点到点 ICP | 否 |
| 1 | AA_ICP | Anderson 加速的点到点 ICP | 否 |
| 2 | FICP | 快速 ICP（固定点迭代） | 否 |
| 3 | RICP | 鲁棒 ICP（Welsch 核 + Anderson 加速），**点到点**，`fricp_node` 的默认 | 否 |
| 4 | PPL | 点到面 ICP | 是 |
| 5 | RPPL | 鲁棒点到面 ICP（Welsch + Gauss-Newton），**点到面**，`fricp_reloc_node` 的默认 | 是 |
| 6 | SparseICP | Lp 稀疏 ICP（点到点） | 否 |
| 7 | SICPPPL | Lp 稀疏 ICP（点到面） | 是 |

注意 3=RICP 在本包里是**点到点**（名字里的 R 指鲁棒核，不是点到面），需要点到面时用 4/5/7。

点到面的三种方法（4/5/7）要求目标点云带法向（PLY/OBJ 里的 `nx,ny,nz`，或
`PointCloud2` 里的 `normal_x/normal_y/normal_z` / `nx/ny/nz` 字段），缺失时会直接报错而不是崩溃。

## 参数

### 算法参数

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `method` | int | `3` | 配准方法编号，见上表 |
| `max_icp` | int | `100` | 最大迭代次数 |
| `stop` | double | `1e-5` | 收敛阈值（相邻两次点云变化量） |
| `anderson_m` | int | `5` | Anderson 加速度的历史窗口长度 m |
| `nu_begin_k` | double | `3.0` | 鲁棒核起始带宽系数（`nu_begin = k × 残差中位数`） |
| `nu_end_k` | double | `1/(3√3)≈0.192450` | 鲁棒核终止带宽系数 |
| `nu_alpha` | double | `0.5` | 鲁棒核带宽收紧系数 |
| `sparse_p` | double | `0.4` | Sparse ICP 的 Lp 范数 p，取值 (0, 2) |
| `center_align` | bool | `true` | 是否对点云去均值（上游 main.cpp 的默认做法，建议保持开启） |
| `print_energy` | bool | `false` | 是否逐次迭代打印能量 |
| `verbose` | bool | `true` | 是否打印缩放系数、耗时等上游风格的中间信息 |

### 初值变换

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `use_init` | bool | `false` | 是否使用初值变换 |
| `init_trans_file` | string | `""` | 初值文件（4×4 文本，可用 `#` 注释），优先级高于 `init_trans` |
| `init_trans` | double[16] | `[]` | 初值变换，16 个数按行主序，原始坐标系、平移为原单位 |

`use_init:=true` 时两者必须给一个，否则启动即报错。初值到算法内部坐标系的换算与上游
`main.cpp` 完全一致：`t_scaled = t_original / scale + R · source_mean − target_mean`。

### 文件模式

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `source_file` | string | `""` | 源点云（`.ply` / `.obj` / `.pcd`），非空即进入文件模式 |
| `target_file` | string | `""` | 目标点云（`.ply` / `.obj` / `.pcd`） |
| `out_dir` | string | `""` | 结果输出目录，空表示不落盘 |
| `exit_after_run` | bool | `true` | 跑完是否退出；`false` 则常驻（结果仍可按需发布） |
| `shutdown_delay` | double | `1.0` | 发布结果后等待多少秒再退出 |

`source_file` 与 `target_file` 必须同时给，只给一个会报错。

### 话题模式

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `source_topic` | string | `/fricp/source` | 源点云话题 |
| `target_topic` | string | `/fricp/target` | 目标点云话题 |
| `registered_topic` | string | `~/registered_cloud` | 配准后源点云话题 |
| `transform_topic` | string | `~/transform` | 配准结果变换话题 |
| `cloud_qos` | string | `sensor_data` | 订阅 QoS：`sensor_data` / `reliable` / `transient_local` |
| `frame_id` | string | `""` | 结果点云坐标系，空则用 target 的 frame（文件模式用 `map`） |
| `child_frame_id` | string | `""` | 结果变换子坐标系，空则用 source 的 frame（文件模式用 `source`） |
| `publish_result` | bool | `true` | 是否发布结果点云与变换 |
| `auto_register` | bool | `false` | 每收到一帧 source 就自动配准一次 |

## 接口

| 类型 | 名称 | 说明 |
| --- | --- | --- |
| 订阅 | `source_topic`（默认 `/fricp/source`） | `sensor_msgs/PointCloud2`，源点云 |
| 订阅 | `target_topic`（默认 `/fricp/target`） | `sensor_msgs/PointCloud2`，目标点云 |
| 服务 | `~/register` | `std_srvs/Trigger`，触发一次配准 |
| 发布 | `~/registered_cloud` | `sensor_msgs/PointCloud2`，配准后的源点云 |
| 发布 | `~/transform` | `geometry_msgs/TransformStamped`，源点云 → 目标点云的变换 |

## 结果验证

用 `data/` 里的样例点云跑默认的 RICP（method=3），与上游给出的
[`data/res/m3trans.txt`](data/res/m3trans.txt) 相比，旋转矩阵最大绝对误差 `5.5e-5`、
平移差 `0.04 mm`（差异来自浮点累加顺序，算法行为一致）：

```bash
ros2 launch fast_robust_icp fricp.launch.py \
  source_file:=$(ros2 pkg prefix fast_robust_icp)/share/fast_robust_icp/data/source.ply \
  target_file:=$(ros2 pkg prefix fast_robust_icp)/share/fast_robust_icp/data/target.ply \
  out_dir:=/tmp/fricp_out
diff <(cat /tmp/fricp_out/m3trans.txt) <(cat src/fast_robust_icp/data/res/m3trans.txt) || true
```

## 与上游实现的差异

只在与 ROS 封装相关、且不改变算法行为的地方做了改动：

1. **参数入口**：命令行 `FRICP target source out method` 改为 launch 参数 / ROS 参数，
   8 种方法仍用编号选择；
2. **`nu_end_k` 参数化**：上游 RPPL 分支把 `nu_end_k` 硬编码成 `1/6`，本包统一由
   `nu_end_k` 参数控制（默认 `1/(3√3)`，与上游 `ICP::Parameters` 默认值一致）。
   想复现上游 RPPL 的数值，请显式传 `nu_end_k:=0.16667`；
3. **法向旋转**：上游写 `reg_pc.ply` 时直接输出源法向（`point_to_point` 不旋转法向），
   本包统一用结果旋转矩阵旋转源法向，保证点云与法向一致；
4. **迭代次数**：上游对 SICP 两个方法打印的是 `ICP::Parameters` 的迭代次数（恒为 0），
   本包改为报告 SICP 自己的迭代次数；
5. **初值不变量**：上游 `ICP::Parameters::init_trans` 默认未初始化，不使用初值时也读它；
   本包在不用初值时显式给单位矩阵，避免未定义行为；
6. **点云读写**：不再使用上游的 `io_pc.h` 处理话题数据，`PointCloud2` 直接与
   `Eigen::Matrix3Xd` 互转，并跳过 NaN/Inf 点；文件模式仍复用上游的 PLY/OBJ 读写，
   但先检查扩展名与文件是否存在（上游对未知扩展名没有返回值）；
7. **PCD 支持**：上游只认 `.ply` / `.obj`，本包新增自研的 PCD 读写
   （`pcd_io.h` / `pcd_io.cpp`，含 `binary_compressed` 的 LZF 解压），并且输出点云格式
   跟随输入（`.pcd` → `.pcd`，`.ply` / `.obj` → `.ply`）。这部分是纯新增能力，
   不改变任何算法行为。

## 包结构

```text
fast_robust_icp/
├── include/fast_robust_icp/
│   ├── registration.h        # 与 ROS 无关的核心接口
│   ├── relocalization.h      # 回环 → 精配准 → 位姿的批处理逻辑（pose.txt / CSV 读写、
│   │                         #   先验地图与体素、局部子图、邻域细化、质量评估与限幅）
│   ├── normal_estimation.h   # kNN PCA 法向估计（原始 PCD 没有法向字段）
│   ├── kdtree_index.h        # nanoflann 的轻封装（nearest / knn / radius）
│   ├── ICP.h / FRICP.h       # 上游算法（点到点 / 点到面 / 鲁棒核 / Anderson 加速）
│   ├── AndersonAcceleration.h / median.h / Types.h
│   ├── io_pc.h               # 上游 PLY / OBJ 读写
│   ├── pcd_io.h              # 自研 PCD 读写（ascii / binary / binary_compressed）
│   └── nanoflann.hpp         # 上游内置的 kd 树
├── src/
│   ├── registration.cpp      # 缩放、去均值、初值换算、方法分派、结果还原与落盘
│   ├── relocalization.cpp    # 回环精配准的实现
│   ├── normal_estimation.cpp
│   ├── kdtree_index.cpp
│   ├── pcd_io.cpp            # PCD 解析（含 LZF 解压）与二进制 PCD 写出
│   ├── fricp_node.cpp        # ROS 2 节点（文件模式 / 话题模式、PointCloud2 互转、服务）
│   └── fricp_reloc_node.cpp  # 重定位批处理节点（读回环 → 逐帧精配准 → 写 CSV / txt）
├── launch/fricp.launch.py    # 全部参数在这里声明（中文说明）
├── launch/fricp_reloc.launch.py
├── docs/
│   ├── 精度评估与局限.md       # 消融、独立评估口径、当前精度上限与已知局限
│   └── 邻域网格细化.md         # 种子搜索的原理、打分方式、代价与参数
└── data/                     # 上游样例点云与参考结果
```

## 许可证

算法部分沿用上游 [Fast-Robust-ICP](https://github.com/yaoyx689/Fast-Robust-ICP) 的许可，
封装代码随本仓库。
