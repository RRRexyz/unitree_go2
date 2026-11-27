"""通过 ros2 launch 批量精配准 btc_desc 的回环结果，逐帧输出精确位姿。

输入是最小数据集三件套（与 btc_desc 的约定一致）：

  map_pcd_file 指定 map 系全局 PCD，或从 map_pcd_dir 和 map_pose_file 拼接先验地图
  <data_root>/campus1_query/velodyne/*.pcd        查询序列
  <data_root>/campus1_query/loop_result.csv       btc_desc_query 输出的回环

典型用法：

  ros2 launch fast_robust_icp fricp_reloc.launch.py \\
      loop_csv:=/home/rex/data/campus/btc_input/campus1_query/loop_result.csv \\
      map_pcd_dir:=/home/rex/data/campus/btc_input/campus1/velodyne \\
      map_pose_file:=/home/rex/data/campus/btc_input/campus1/pose.txt \\
      query_pcd_dir:=/home/rex/data/campus/btc_input/campus1_query/velodyne \\
      output_csv:=/home/rex/data/campus/btc_input/campus1_query/reloc_result.csv \\
      out_trans_dir:=/home/rex/data/campus/btc_input/campus1_query/reloc_trans \\
      save_transforms:=true

使用全局 PCD 且 csv_mode=absolute 时，用 map_pcd_file:=/path/to/global.pcd
替换示例中的 map_pcd_dir 和 map_pose_file。csv_mode=compose 还需要候选帧的位姿文件。

处理流程（每帧）：
  1. 先验地图只建一次（体素降采样 + 全局 KD-tree）；
  2. 按回环给的绝对位姿（csv_mode=absolute）裁一块局部子图，估法向；
  3. 用回环四元数和平移将查询点云变到地图系；
  4. 从该位姿直接做鲁棒点到面 ICP（method=5）或普通点到面 ICP（method=4）；
  5. 用内点率 + 截尾 RMSE 判定，写 CSV（每帧一行）。

也可以直接 ros2 run fast_robust_icp fricp_reloc_node --ros-args -p loop_csv:=...
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LOGGER = get_logger("fricp_reloc_launch")

# 与 src/fricp_reloc_node.cpp 里的默认值保持一致；launch 参数是唯一入口，这里就是"参数表"
# 每项：(参数名, 默认值, 类型, 说明)
PARAMETERS = [
    # ---- 输入输出 ----
    ("loop_csv", "", str,
     "btc_desc_query 输出的回环 CSV，必须包含完整四元数 qx,qy,qz,qw"),
    ("map_pcd_file", "", str, "map 系下的全局 PCD，提供时优先作为先验地图"),
    ("map_pcd_dir", "", str, "先验地图（建库序列）的 PCD 目录，文件名是 6 位序号"),
    ("map_pose_file", "", str, "建库序列的 pose.txt（每行 时间戳 x y z qx qy qz qw）"),
    ("query_pcd_dir", "", str, "查询帧 PCD 目录，与 loop_csv 的 query_id 对应"),
    ("output_csv", "", str, "精配准结果 CSV 输出路径"),
    ("out_trans_dir", "", str, "每帧 4x4 变换 txt 的输出目录，空表示不落盘"),
    ("save_transforms", "false", bool, "是否把每帧的 4x4 变换写到 out_trans_dir"),
    ("csv_mode", "absolute", str,
     "回环位姿语义：absolute=直接使用 T_map<-lidar（no_pose:=true），"
     "compose=将 T_cand<-query 与候选帧位姿复合"),

    # ---- 先验地图与局部子图 ----
    ("voxel_leaf", "0.3", float, "先验地图体素边长（米）"),
    ("submap_radius", "20.0", float, "局部子图半径（米）：以初值为中心裁取配准目标"),
    ("submap_z_half", "20.0", float, "局部子图 z 方向半高（米）"),
    ("source_radius", "20.0", float,
     "查询帧裁剪半径（米），建议略小于 submap_radius，让源点都有目标点覆盖"),
    ("normal_k", "10", int, "法向估计的邻域点数"),

    # ---- 配准算法 ----
    ("method", "5", int,
     "配准方法：4=普通点到面 ICP，5=鲁棒点到面 ICP（默认）"),
    ("max_icp", "50", int, "最大迭代次数"),
    ("stop", "1e-5", float, "收敛阈值：相邻两次变换之差的范数小于该值即停止"),
    ("anderson_m", "5", int, "Anderson 加速度的历史窗口长度 m"),
    ("nu_begin_k", "3.0", float, "鲁棒核起始带宽系数（nu_begin = k * 残差中位数）"),
    ("nu_end_k", "0.1924500897298753", float, "鲁棒核终止带宽系数，1/(3*sqrt(3))"),
    ("nu_alpha", "0.5", float, "鲁棒核带宽收紧系数"),
    ("verbose", "true", bool, "是否打印建图/配准的中间信息与分阶段耗时"),

    # ---- 质量评估 ----
    ("eval_inlier_dist", "0.3", float,
     "内点判定距离（米）：精配准后的点落在先验地图该距离内算内点"),
    ("eval_trim_ratio", "0.7", float, "计算 RMSE 时只用距离最小的这一比例点"),
    ("accept_fitness", "0.25", float, "内点率门限，低于它认为这一帧配准失败"),
    ("accept_rmse", "0.60", float,
     "截尾 RMSE 门限（米）：先验地图按体素降采样，点间距本身就有 0.3 m 量级"),

    # ---- 修正量限幅（相对 CSV 初值）----
    ("max_shift_xy", "8.0", float,
     "允许的最大 xy 修正量（米）：超过说明 ICP 滑到重复结构上了，退回初值"),
    ("max_shift_z", "4.0", float, "允许的最大 z 修正量（米）"),
    ("max_shift_yaw_deg", "25.0", float, "允许的最大航向修正量（度）"),
    ("max_refine_shift_xy", "1.0", float,
     "ICP 允许的最大 xy 修正（米），与 max_shift_xy 取较小值"),
    ("max_refine_shift_z", "1.0", float, "ICP 允许的最大 z 修正（米），与 max_shift_z 取较小值"),
    ("max_refine_yaw_deg", "3.0", float, "ICP 允许的最大航向修正（度），与 max_shift_yaw_deg 取较小值"),

    # ---- 调试 ----
    ("max_queries", "0", int, "最多处理多少个查询帧，0 表示全部"),
    ("max_candidates", "4", int, "同一查询帧最多试几条回环，0 表示不限"),
    ("log_level", "info", str, "节点日志级别：debug / info / warn / error / fatal"),
]


def _fail(message):
    """参数非法时打印一行中文错误并结束 launch，避免 Python traceback 干扰阅读。"""
    LOGGER.error(message)
    return [Shutdown(reason=message)]


def _to_bool(name, text):
    """把 launch 参数（字符串）转成 bool。"""
    lower = text.strip().lower()
    if lower in ("true", "1", "yes", "on"):
        return True
    if lower in ("false", "0", "no", "off", ""):
        return False
    raise ValueError(f"参数 {name} 需要 bool 值（true/false），实际收到 '{text}'")


def _convert(name, raw, kind):
    """按参数表里的类型转换 launch 参数的值。"""
    if kind is bool:
        return _to_bool(name, raw)
    if kind is int:
        return int(raw.strip())
    if kind is float:
        return float(raw.strip())
    if kind is str:
        return raw
    raise ValueError(f"参数 {name} 的类型未定义")


def _launch_setup(context, *args, **kwargs):
    """把 launch 参数转换成节点参数，顺带做取值范围校验。"""
    values = {}
    for name, _default, kind, _description in PARAMETERS:
        try:
            values[name] = _convert(name, LaunchConfiguration(name).perform(context), kind)
        except ValueError as error:
            return _fail(str(error))

    # ---- 必填项 ----
    for name in ("loop_csv", "query_pcd_dir", "output_csv"):
        if not values[name]:
            return _fail(f"参数 {name} 不能为空")
    if not values["map_pcd_file"] and not (values["map_pcd_dir"] and values["map_pose_file"]):
        return _fail("请提供 map_pcd_file，或同时提供 map_pcd_dir 和 map_pose_file")

    # ---- 取值范围校验 ----
    if values["csv_mode"] not in ("absolute", "compose"):
        return _fail(
            f"参数 csv_mode 只能是 absolute 或 compose，实际为 {values['csv_mode']}")
    if values["csv_mode"] == "compose" and not values["map_pose_file"]:
        return _fail("csv_mode=compose 需要 map_pose_file 提供候选帧位姿")
    if values["voxel_leaf"] <= 0.0:
        return _fail("参数 voxel_leaf 必须大于 0")
    if values["submap_radius"] <= 0.0 or values["submap_z_half"] <= 0.0:
        return _fail("参数 submap_radius 与 submap_z_half 必须大于 0")
    if values["source_radius"] <= 0.0:
        return _fail("参数 source_radius 必须大于 0")
    if values["source_radius"] > values["submap_radius"] + 5.0:
        return _fail("参数 source_radius 不建议明显大于 submap_radius，否则源点会大量落空")
    if values["normal_k"] < 3:
        return _fail("参数 normal_k 必须大于等于 3")
    if values["method"] not in (4, 5):
        return _fail(f"参数 method 必须为 4 或 5，实际为 {values['method']}")
    if values["max_icp"] <= 0:
        return _fail("参数 max_icp 必须大于 0")
    if values["stop"] <= 0.0:
        return _fail("参数 stop 必须大于 0")
    if values["anderson_m"] < 1:
        return _fail("参数 anderson_m 必须大于等于 1")
    for name in ("nu_begin_k", "nu_end_k", "nu_alpha"):
        if values[name] <= 0.0:
            return _fail(f"参数 {name} 必须大于 0")
    if values["eval_inlier_dist"] <= 0.0:
        return _fail("参数 eval_inlier_dist 必须大于 0")
    if not 0.0 < values["eval_trim_ratio"] <= 1.0:
        return _fail("参数 eval_trim_ratio 必须在 (0, 1] 区间内")
    if values["accept_fitness"] < 0.0 or values["accept_rmse"] <= 0.0:
        return _fail("参数 accept_fitness 不能为负，accept_rmse 必须大于 0")
    for name in ("max_shift_xy", "max_shift_z", "max_shift_yaw_deg",
                 "max_refine_shift_xy", "max_refine_shift_z", "max_refine_yaw_deg"):
        if values[name] < 0.0:
            return _fail(f"参数 {name} 不能为负数")
    if values["max_queries"] < 0 or values["max_candidates"] < 0:
        return _fail("参数 max_queries / max_candidates 不能为负数")
    if values["save_transforms"] and not values["out_trans_dir"]:
        return _fail("save_transforms=true 时必须给 out_trans_dir")

    # ---- 组装节点参数（类型必须与节点 declare_parameter 一致）----
    node_parameters = {}
    for name, _default, _kind, _description in PARAMETERS:
        if name in ("log_level",):
            continue
        node_parameters[name] = values[name]

    node = Node(
        package="fast_robust_icp",
        executable="fricp_reloc_node",
        name="fricp_reloc_node",
        output="screen",
        parameters=[node_parameters],
        arguments=["--ros-args", "--log-level", values["log_level"]],
    )

    map_source = values["map_pcd_file"] or values["map_pcd_dir"]
    LOGGER.info(
        f"启动 fricp_reloc_node：回环 {values['loop_csv']}，先验地图 {map_source}，"
        f"csv_mode={values['csv_mode']}，method={values['method']}，"
        f"体素 {values['voxel_leaf']:g} m，子图半径 {values['submap_radius']:g} m，"
        f"输出 {values['output_csv']}")
    return [node]


def generate_launch_description():
    declared = []
    for name, default, _kind, description in PARAMETERS:
        declared.append(
            DeclareLaunchArgument(name, default_value=default, description=description))
    return LaunchDescription(declared + [OpaqueFunction(function=_launch_setup)])
