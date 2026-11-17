"""通过 ros2 launch 批量精配准 btc_desc 的回环结果，逐帧输出精确位姿。

输入是最小数据集三件套（与 btc_desc 的约定一致）：

  <data_root>/campus1/velodyne/*.pcd + pose.txt   建库序列，即"先验地图"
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

处理流程（每帧）：
  1. 先验地图只建一次（体素降采样 + 全局 KD-tree）；
  2. 按回环给的绝对位姿（csv_mode=absolute）裁一块局部子图，估法向；
  3. 在初值邻域做小范围 4 自由度搜索（xy/z/yaw），把起点纠到内点率高的位置；
  4. 从该起点跑鲁棒点到面精配准，只允许小幅修正；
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
     "回环结果 CSV（btc_desc_query 的输出，列：query_id,cand_id,score,tx,ty,tz,yaw）"),
    ("map_pcd_dir", "", str, "先验地图（建库序列）的 PCD 目录，文件名是 6 位序号"),
    ("map_pose_file", "", str, "建库序列的 pose.txt（每行 时间戳 x y z qx qy qz qw）"),
    ("query_pcd_dir", "", str, "查询帧 PCD 目录，与 loop_csv 的 query_id 对应"),
    ("output_csv", "", str, "精配准结果 CSV 输出路径"),
    ("out_trans_dir", "", str, "每帧 4x4 变换 txt 的输出目录，空表示不落盘"),
    ("save_transforms", "false", bool, "是否把每帧的 4x4 变换写到 out_trans_dir"),
    ("csv_mode", "absolute", str,
     "回环位姿语义：absolute=tx ty tz yaw 就是 T_map<-lidar（no_pose:=true 的情形）；"
     "compose=把它当成 T_cand<-query，与候选帧位姿复合"),

    # ---- 先验地图与局部子图 ----
    ("voxel_leaf", "0.3", float, "先验地图体素边长（米）"),
    ("submap_radius", "20.0", float, "局部子图半径（米）：以初值为中心裁取配准目标"),
    ("submap_z_half", "20.0", float, "局部子图 z 方向半高（米）"),
    ("source_radius", "20.0", float,
     "查询帧裁剪半径（米），建议略小于 submap_radius，让源点都有目标点覆盖"),
    ("normal_k", "10", int, "法向估计的邻域点数"),

    # ---- 配准算法 ----
    ("method", "5", int,
     "配准方法：0=ICP 1=AA-ICP 2=FICP 3=RICP(点到点) 4=点到面ICP 5=鲁棒点到面ICP(RPPL) "
     "6=SparseICP 7=Sparse点到面"),
    ("max_icp", "50", int, "最大迭代次数"),
    ("stop", "1e-5", float, "收敛阈值：相邻两次变换之差的范数小于该值即停止"),
    ("anderson_m", "5", int, "Anderson 加速度的历史窗口长度 m"),
    ("nu_begin_k", "3.0", float, "鲁棒核起始带宽系数（nu_begin = k * 残差中位数）"),
    ("nu_end_k", "0.1924500897298753", float, "鲁棒核终止带宽系数，1/(3*sqrt(3))"),
    ("nu_alpha", "0.5", float, "鲁棒核带宽收紧系数"),
    ("sparse_p", "0.4", float, "Sparse ICP 的 Lp 范数 p，取值 (0, 2)"),
    ("center_align", "true", bool, "是否对点云去均值（推荐开启）"),
    ("print_energy", "false", bool, "是否逐次迭代打印能量"),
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
    ("keep_init_if_worse", "true", bool, "精配准后内点率反而变差时，是否保留初值"),

    # ---- 初值邻域细化（种子）----
    ("refine_seed", "true", bool,
     "是否在 ICP 前先做初值邻域小范围搜索（回环粗位姿的误差主要在 z 与几度航向）"),
    ("seed_xy", "1.5", float, "邻域搜索的 xy 幅度（米）"),
    ("seed_xy_step", "0.5", float, "邻域搜索的 xy 步长（米）"),
    ("seed_z", "1.5", float, "邻域搜索的 z 幅度（米）"),
    ("seed_z_step", "0.25", float, "邻域搜索的 z 步长（米）"),
    ("seed_yaw_deg", "6.0", float, "邻域搜索的航向幅度（度）"),
    ("seed_yaw_step", "2.0", float, "邻域搜索的航向步长（度）"),
    ("seed_points", "1500", int, "邻域搜索打分时最多使用的查询点数"),
    ("seed_min_gain", "0.01", float, "种子内点率比初值高出多少才采纳"),

    # ---- ICP 相对起点的修正量限幅 ----
    ("max_refine_shift_xy", "1.0", float,
     "ICP 相对起点允许的最大 xy 修正（米），超过就保留邻域细化结果"),
    ("max_refine_shift_z", "1.0", float, "ICP 相对起点允许的最大 z 修正（米）"),
    ("max_refine_yaw_deg", "3.0", float, "ICP 相对起点允许的最大航向修正（度）"),

    # ---- 多假设兜底 ----
    ("enable_fallback", "false", bool,
     "质量不达标时是否再做一次更大范围的局部多假设兜底（配合 refine_seed 已很少需要）"),
    ("fallback_xy", "3.0", float, "兜底搜索的 xy 扰动幅度（米）"),
    ("fallback_z", "2.0", float, "兜底搜索的 z 扰动幅度（米）"),
    ("fallback_yaw_deg", "15.0", float, "兜底搜索的 yaw 扰动幅度（度）"),
    ("fallback_keep", "2", int, "兜底粗搜后保留几个假设做完整 ICP"),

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
    for name in ("loop_csv", "map_pcd_dir", "map_pose_file", "query_pcd_dir", "output_csv"):
        if not values[name]:
            return _fail(f"参数 {name} 不能为空")

    # ---- 取值范围校验 ----
    if values["csv_mode"] not in ("absolute", "compose"):
        return _fail(
            f"参数 csv_mode 只能是 absolute 或 compose，实际为 {values['csv_mode']}")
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
    if not 0 <= values["method"] <= 7:
        return _fail(f"参数 method 必须在 0~7 之间，实际为 {values['method']}")
    if values["max_icp"] <= 0:
        return _fail("参数 max_icp 必须大于 0")
    if values["stop"] <= 0.0:
        return _fail("参数 stop 必须大于 0")
    if values["anderson_m"] < 1:
        return _fail("参数 anderson_m 必须大于等于 1")
    for name in ("nu_begin_k", "nu_end_k", "nu_alpha"):
        if values[name] <= 0.0:
            return _fail(f"参数 {name} 必须大于 0")
    if not 0.0 < values["sparse_p"] < 2.0:
        return _fail("参数 sparse_p 必须在 (0, 2) 区间内")
    if values["eval_inlier_dist"] <= 0.0:
        return _fail("参数 eval_inlier_dist 必须大于 0")
    if not 0.0 < values["eval_trim_ratio"] <= 1.0:
        return _fail("参数 eval_trim_ratio 必须在 (0, 1] 区间内")
    if values["accept_fitness"] < 0.0 or values["accept_rmse"] <= 0.0:
        return _fail("参数 accept_fitness 不能为负，accept_rmse 必须大于 0")
    for name in ("max_shift_xy", "max_shift_z", "max_shift_yaw_deg",
                 "max_refine_shift_xy", "max_refine_shift_z", "max_refine_yaw_deg",
                 "seed_xy", "seed_z", "seed_yaw_deg"):
        if values[name] < 0.0:
            return _fail(f"参数 {name} 不能为负数")
    for name in ("seed_xy_step", "seed_z_step", "seed_yaw_step"):
        if values[name] <= 0.0:
            return _fail(f"参数 {name} 必须大于 0")
    if values["seed_points"] < 100:
        return _fail("参数 seed_points 至少要 100")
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

    LOGGER.info(
        f"启动 fricp_reloc_node：回环 {values['loop_csv']}，先验地图 {values['map_pcd_dir']}，"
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
