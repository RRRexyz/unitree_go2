"""通过 ros2 launch 启动 FRICP 配准节点。

所有配准参数都在本文件里声明为 launch 参数，节点的可执行文件本身不再解析命令行参数。
两种用法（由 source_file / target_file 是否给出自动判定）：

  # 话题模式：订阅两路 PointCloud2，由 std_srvs/Trigger 服务 ~/register 触发配准
  ros2 launch fast_robust_icp fricp.launch.py

  # 文件模式：启动后立刻配准一次，结果写到 out_dir
  ros2 launch fast_robust_icp fricp.launch.py \\
      source_file:=$(ros2 pkg prefix fast_robust_icp)/share/fast_robust_icp/data/source.ply \\
      target_file:=$(ros2 pkg prefix fast_robust_icp)/share/fast_robust_icp/data/target.ply \\
      out_dir:=/tmp/fricp_out

  # 换算法 / 换参数
  ros2 launch fast_robust_icp fricp.launch.py method:=4 max_icp:=60

也可以直接 ros2 run fast_robust_icp fricp_node --ros-args -p method:=4 ...
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LOGGER = get_logger("fricp_launch")

# 与 src/fricp_node.cpp 里的默认值保持一致；launch 参数是唯一入口，这里就是"参数表"
# 每项：(参数名, 默认值, 类型, 说明)
PARAMETERS = [
    ("method", "3", int,
     "配准方法：0=ICP 1=AA-ICP 2=FICP 3=RICP 4=点到面ICP 5=鲁棒点到面ICP 6=SparseICP "
     "7=Sparse点到面"),
    ("max_icp", "100", int, "最大迭代次数"),
    ("stop", "1e-5", float, "收敛阈值：相邻两次变换之差的范数小于该值即停止"),
    ("anderson_m", "5", int, "Anderson 加速度的历史窗口长度 m"),
    ("nu_begin_k", "3.0", float, "鲁棒核起始带宽系数（nu_begin = k * 残差中位数）"),
    ("nu_end_k", "0.1924500897298753", float, "鲁棒核终止带宽系数，1/(3*sqrt(3))"),
    ("nu_alpha", "0.5", float, "鲁棒核带宽收紧系数"),
    ("sparse_p", "0.4", float, "Sparse ICP 的 Lp 范数 p，取值 (0, 2)"),
    ("center_align", "true", bool, "是否对点云去均值（推荐开启，与上游实现一致）"),
    ("print_energy", "false", bool, "是否逐次迭代打印能量"),
    ("verbose", "true", bool, "是否打印缩放系数等上游风格的中间信息"),

    ("use_init", "false", bool, "是否使用初值变换"),
    ("init_trans_file", "", str, "初值变换文件（4x4 文本），优先级高于 init_trans"),
    ("init_trans", "", str,
     "初值变换，16 个数按行主序用逗号或空格分隔，例如 "
     "'1,0,0,0.1, 0,1,0,0, 0,0,1,0, 0,0,0,1'"),

    ("source_file", "", str, "文件模式：源点云文件（.ply/.obj）"),
    ("target_file", "", str, "文件模式：目标点云文件（.ply/.obj）"),
    ("out_dir", "", str, "文件模式：结果输出目录，空表示不落盘"),

    ("source_topic", "/fricp/source", str, "话题模式：源点云话题"),
    ("target_topic", "/fricp/target", str, "话题模式：目标点云话题"),
    ("registered_topic", "~/registered_cloud", str, "配准后源点云话题"),
    ("transform_topic", "~/transform", str, "配准结果变换话题"),
    ("cloud_qos", "sensor_data", str,
     "话题模式的订阅 QoS：sensor_data / reliable / transient_local"),
    ("frame_id", "", str, "结果点云的坐标系，空则用 target 的 frame（文件模式用 map）"),
    ("child_frame_id", "", str, "结果变换的子坐标系，空则用 source 的 frame（文件模式用 source）"),
    ("publish_result", "true", bool, "是否发布配准结果点云与变换"),
    ("exit_after_run", "true", bool, "文件模式跑完后是否退出（false 则常驻）"),
    ("shutdown_delay", "1.0", float, "文件模式发布结果后等待多久再退出（秒）"),
    ("auto_register", "false", bool, "话题模式是否每收到一帧 source 就自动配准"),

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


def _to_double_list(name, text):
    """把 '1,0,0,0.1 ...' 这样的字符串转成 double 列表。"""
    stripped = text.strip()
    if not stripped:
        return []
    tokens = stripped.replace(",", " ").split()
    try:
        return [float(token) for token in tokens]
    except ValueError as error:
        raise ValueError(f"参数 {name} 需要一组数字，实际收到 '{text}'") from error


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

    # ---- 取值范围校验，尽早给出清晰的错误，而不是等节点内部报错 ----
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
    if values["shutdown_delay"] < 0.0:
        return _fail("参数 shutdown_delay 不能为负数")

    try:
        init_trans = _to_double_list("init_trans", values["init_trans"])
    except ValueError as error:
        return _fail(str(error))
    if init_trans and len(init_trans) != 16:
        return _fail(
            f"参数 init_trans 需要 16 个数（4x4 行主序），实际给了 {len(init_trans)} 个")

    file_mode = bool(values["source_file"]) or bool(values["target_file"])
    if file_mode and not (values["source_file"] and values["target_file"]):
        return _fail("文件模式需要同时给出 source_file 和 target_file")
    if values["use_init"] and not values["init_trans_file"] and not init_trans:
        return _fail("use_init=true 时必须给 init_trans_file 或 init_trans")

    # ---- 组装节点参数（类型必须与节点 declare_parameter 一致）----
    node_parameters = {}
    for name, _default, _kind, _description in PARAMETERS:
        if name in ("init_trans", "log_level"):
            continue  # init_trans 单独处理，log_level 走 --ros-args
        node_parameters[name] = values[name]
    if init_trans:
        node_parameters["init_trans"] = init_trans

    node = Node(
        package="fast_robust_icp",
        executable="fricp_node",
        name="fricp_node",
        output="screen",
        parameters=[node_parameters],
        arguments=["--ros-args", "--log-level", values["log_level"]],
    )

    if file_mode:
        mode = f"文件模式（target={values['target_file']}）"
    else:
        mode = (f"话题模式（source={values['source_topic']} target={values['target_topic']}，"
                f"auto_register={values['auto_register']}）")
    LOGGER.info(
        f"启动 fricp_node：{mode}，method={values['method']}，"
        f"max_icp={values['max_icp']}，stop={values['stop']:g}")
    return [node]


def generate_launch_description():
    declared = []
    for name, default, _kind, description in PARAMETERS:
        declared.append(
            DeclareLaunchArgument(name, default_value=default, description=description))
    return LaunchDescription(declared + [OpaqueFunction(function=_launch_setup)])
