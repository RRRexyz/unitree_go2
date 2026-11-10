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
| 3 | RICP | 鲁棒 ICP（Welsch 核 + Anderson 加速），**默认** | 否 |
| 4 | PPL | 点到面 ICP | 是 |
| 5 | RPPL | 鲁棒点到面 ICP（Welsch + Gauss-Newton） | 是 |
| 6 | SparseICP | Lp 稀疏 ICP（点到点） | 否 |
| 7 | SICPPPL | Lp 稀疏 ICP（点到面） | 是 |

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
│   ├── ICP.h / FRICP.h       # 上游算法（点到点 / 点到面 / 鲁棒核 / Anderson 加速）
│   ├── AndersonAcceleration.h / median.h / Types.h
│   ├── io_pc.h               # 上游 PLY / OBJ 读写
│   ├── pcd_io.h              # 自研 PCD 读写（ascii / binary / binary_compressed）
│   └── nanoflann.hpp         # 上游内置的 kd 树
├── src/
│   ├── registration.cpp      # 缩放、去均值、初值换算、方法分派、结果还原与落盘
│   ├── pcd_io.cpp            # PCD 解析（含 LZF 解压）与二进制 PCD 写出
│   └── fricp_node.cpp        # ROS 2 节点（文件模式 / 话题模式、PointCloud2 互转、服务）
├── launch/fricp.launch.py    # 全部参数在这里声明（中文说明）
└── data/                     # 上游样例点云与参考结果
```

## 许可证

算法部分沿用上游 [Fast-Robust-ICP](https://github.com/yaoyx689/Fast-Robust-ICP) 的许可，
封装代码随本仓库。
