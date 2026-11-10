// FRICP 配准节点
//
// 两种运行方式（由参数自动判定，不需要额外的开关）：
//   1. 文件模式：source_file / target_file 都非空时，启动后立刻配准一次，
//      可选把 m<method>trans.txt、m<method>reg_pc.ply 写到 out_dir。
//   2. 话题模式：否则订阅 source_topic、target_topic 两路 sensor_msgs/PointCloud2，
//      由 std_srvs/Trigger 服务 ~/register 触发配准；auto_register=true 时每收到一帧
//      source 就自动与最新的 target 配准一次。
//
// 所有参数都通过 ros2 launch（或 --ros-args -p）传入，节点内部不再解析命令行。

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "fast_robust_icp/registration.h"

namespace fast_robust_icp
{
namespace
{

// 参数默认值集中在这里：launch/fricp.launch.py 里的默认值要和它们保持一致
constexpr int kDefaultMethod = 3;
constexpr int kDefaultMaxIcp = 100;
constexpr double kDefaultStop = 1e-5;
constexpr int kDefaultAndersonM = 5;
constexpr double kDefaultNuBeginK = 3.0;
constexpr double kDefaultNuEndK = 1.0 / (3.0 * 1.7320508075688772);  // 1/(3*sqrt(3))
constexpr double kDefaultNuAlpha = 0.5;
constexpr double kDefaultSparseP = 0.4;

/// 在 PointCloud2 的 fields 里找一个字段，找不到返回 -1
int find_field(const sensor_msgs::msg::PointCloud2 & msg, const std::vector<std::string> & names)
{
  for (const auto & field : msg.fields) {
    if (std::find(names.begin(), names.end(), field.name) != names.end()) {
      return static_cast<int>(&field - &msg.fields[0]);
    }
  }
  return -1;
}

/// 从 PointCloud2 的 data 里按字段描述读一个 float/double
bool read_scalar(
  const sensor_msgs::msg::PointCloud2 & msg, std::size_t offset,
  uint8_t datatype, double * value)
{
  if (datatype == sensor_msgs::msg::PointField::FLOAT32) {
    if (offset + sizeof(float) > msg.data.size()) {
      return false;
    }
    float raw = 0.0F;
    std::memcpy(&raw, &msg.data[offset], sizeof(float));
    *value = static_cast<double>(raw);
    return true;
  }
  if (datatype == sensor_msgs::msg::PointField::FLOAT64) {
    if (offset + sizeof(double) > msg.data.size()) {
      return false;
    }
    double raw = 0.0;
    std::memcpy(&raw, &msg.data[offset], sizeof(double));
    *value = raw;
    return true;
  }
  return false;  // 其它类型（uint16 深度图、RGB 等）不支持
}

/// PointCloud2 -> 3xN 矩阵；只保留 x/y/z 都是有限值的点
bool cloud2_to_matrices(
  const sensor_msgs::msg::PointCloud2 & msg,
  Eigen::Matrix3Xd * points, Eigen::Matrix3Xd * normals, std::string * error)
{
  const int ix = find_field(msg, {"x"});
  const int iy = find_field(msg, {"y"});
  const int iz = find_field(msg, {"z"});
  if (ix < 0 || iy < 0 || iz < 0) {
    *error = "点云缺少 x / y / z 字段";
    return false;
  }
  const int inx = find_field(msg, {"normal_x", "nx"});
  const int iny = find_field(msg, {"normal_y", "ny"});
  const int inz = find_field(msg, {"normal_z", "nz"});
  const bool with_normals = inx >= 0 && iny >= 0 && inz >= 0;

  const auto & fx = msg.fields[static_cast<std::size_t>(ix)];
  const auto & fy = msg.fields[static_cast<std::size_t>(iy)];
  const auto & fz = msg.fields[static_cast<std::size_t>(iz)];
  for (const auto * field : {&fx, &fy, &fz}) {
    if (field->datatype != sensor_msgs::msg::PointField::FLOAT32 &&
      field->datatype != sensor_msgs::msg::PointField::FLOAT64)
    {
      *error = "点云 x / y / z 字段不是 float32 / float64，暂不支持";
      return false;
    }
  }

  const std::size_t total = static_cast<std::size_t>(msg.width) * msg.height;
  if (total == 0 || msg.point_step == 0) {
    *error = "点云为空";
    return false;
  }

  std::vector<Eigen::Vector3d> valid_points;
  std::vector<Eigen::Vector3d> valid_normals;
  valid_points.reserve(total);
  if (with_normals) {
    valid_normals.reserve(total);
  }

  for (std::size_t i = 0; i < total; ++i) {
    const std::size_t base = i * msg.point_step;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    if (!read_scalar(msg, base + fx.offset, fx.datatype, &x) ||
      !read_scalar(msg, base + fy.offset, fy.datatype, &y) ||
      !read_scalar(msg, base + fz.offset, fz.datatype, &z))
    {
      *error = "点云数据长度与 point_step / width 不一致";
      return false;
    }
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;  // 传感器常用 NaN 表示无效点
    }
    valid_points.emplace_back(x, y, z);
    if (with_normals) {
      double nx = 0.0;
      double ny = 0.0;
      double nz = 0.0;
      if (read_scalar(msg, base + msg.fields[static_cast<std::size_t>(inx)].offset,
        msg.fields[static_cast<std::size_t>(inx)].datatype, &nx) &&
        read_scalar(msg, base + msg.fields[static_cast<std::size_t>(iny)].offset,
        msg.fields[static_cast<std::size_t>(iny)].datatype, &ny) &&
        read_scalar(msg, base + msg.fields[static_cast<std::size_t>(inz)].offset,
        msg.fields[static_cast<std::size_t>(inz)].datatype, &nz) &&
        std::isfinite(nx) && std::isfinite(ny) && std::isfinite(nz))
      {
        valid_normals.emplace_back(nx, ny, nz);
      } else {
        valid_normals.emplace_back(0.0, 0.0, 0.0);
      }
    }
  }

  if (valid_points.size() < 3) {
    *error = "点云中有效点不足 3 个";
    return false;
  }

  points->resize(3, static_cast<Eigen::Index>(valid_points.size()));
  for (std::size_t i = 0; i < valid_points.size(); ++i) {
    points->col(static_cast<Eigen::Index>(i)) = valid_points[i];
  }
  if (with_normals && valid_normals.size() == valid_points.size()) {
    normals->resize(3, static_cast<Eigen::Index>(valid_normals.size()));
    for (std::size_t i = 0; i < valid_normals.size(); ++i) {
      normals->col(static_cast<Eigen::Index>(i)) = valid_normals[i];
    }
  } else {
    normals->resize(3, 0);
  }
  return true;
}

/// 3xN 矩阵 -> PointCloud2（统一用 FLOAT32 输出，有法向时一并输出）
sensor_msgs::msg::PointCloud2 matrices_to_cloud2(
  const Eigen::Matrix3Xd & points, const Eigen::Matrix3Xd & normals,
  const std_msgs::msg::Header & header)
{
  const bool with_normals = normals.cols() == points.cols() && normals.cols() > 0;

  sensor_msgs::msg::PointCloud2 msg;
  msg.header = header;
  msg.height = 1;
  msg.width = static_cast<uint32_t>(points.cols());
  msg.is_bigendian = false;
  msg.is_dense = true;

  auto add_field = [&msg](const std::string & name, uint32_t offset) {
      sensor_msgs::msg::PointField field;
      field.name = name;
      field.offset = offset;
      field.datatype = sensor_msgs::msg::PointField::FLOAT32;
      field.count = 1;
      msg.fields.push_back(field);
    };
  add_field("x", 0);
  add_field("y", 4);
  add_field("z", 8);
  if (with_normals) {
    add_field("normal_x", 12);
    add_field("normal_y", 16);
    add_field("normal_z", 20);
  }
  msg.point_step = with_normals ? 24U : 12U;
  msg.row_step = msg.point_step * msg.width;
  msg.data.resize(static_cast<std::size_t>(msg.row_step) * msg.height);

  for (std::size_t i = 0; i < static_cast<std::size_t>(points.cols()); ++i) {
    const std::size_t base = i * msg.point_step;
    const float x = static_cast<float>(points(0, static_cast<Eigen::Index>(i)));
    const float y = static_cast<float>(points(1, static_cast<Eigen::Index>(i)));
    const float z = static_cast<float>(points(2, static_cast<Eigen::Index>(i)));
    std::memcpy(&msg.data[base + 0], &x, sizeof(float));
    std::memcpy(&msg.data[base + 4], &y, sizeof(float));
    std::memcpy(&msg.data[base + 8], &z, sizeof(float));
    if (with_normals) {
      const float nx = static_cast<float>(normals(0, static_cast<Eigen::Index>(i)));
      const float ny = static_cast<float>(normals(1, static_cast<Eigen::Index>(i)));
      const float nz = static_cast<float>(normals(2, static_cast<Eigen::Index>(i)));
      std::memcpy(&msg.data[base + 12], &nx, sizeof(float));
      std::memcpy(&msg.data[base + 16], &ny, sizeof(float));
      std::memcpy(&msg.data[base + 20], &nz, sizeof(float));
    }
  }
  return msg;
}

/// 4x4 变换 -> TransformStamped
geometry_msgs::msg::TransformStamped transform_to_msg(
  const Eigen::Matrix4d & transform, const std_msgs::msg::Header & header,
  const std::string & child_frame_id)
{
  Eigen::Quaterniond quaternion(transform.block<3, 3>(0, 0));
  quaternion.normalize();

  geometry_msgs::msg::TransformStamped msg;
  msg.header = header;
  msg.child_frame_id = child_frame_id;
  msg.transform.translation.x = transform(0, 3);
  msg.transform.translation.y = transform(1, 3);
  msg.transform.translation.z = transform(2, 3);
  msg.transform.rotation.x = quaternion.x();
  msg.transform.rotation.y = quaternion.y();
  msg.transform.rotation.z = quaternion.z();
  msg.transform.rotation.w = quaternion.w();
  return msg;
}

}  // namespace

class FricpNode : public rclcpp::Node
{
public:
  enum class Mode { kFiles, kTopics };

  FricpNode()
  : rclcpp::Node("fricp_node")
  {
    declare_parameters();
    valid_ = load_parameters() && resolve_init_transform() && create_interfaces();
  }

  bool valid() const {return valid_;}
  Mode mode() const {return mode_;}
  bool exit_after_run() const {return exit_after_run_;}
  double shutdown_delay() const {return shutdown_delay_;}

  /// 文件模式：读文件 -> 配准 -> 可选落盘/发布，返回是否成功
  bool run_file_mode()
  {
    Eigen::Matrix3Xd source;
    Eigen::Matrix3Xd source_normals;
    Eigen::Matrix3Xd source_colors;
    Eigen::Matrix3Xd target;
    Eigen::Matrix3Xd target_normals;
    Eigen::Matrix3Xd target_colors;
    std::string error;

    CloudFormat source_format = CloudFormat::kPly;
    if (!detect_cloud_format(source_file_, &source_format, &error) ||
      !read_point_cloud(source_file_, &source, &source_normals, &source_colors, &error))
    {
      RCLCPP_ERROR(this->get_logger(), "%s", error.c_str());
      return false;
    }
    if (!read_point_cloud(target_file_, &target, &target_normals, &target_colors, &error)) {
      RCLCPP_ERROR(this->get_logger(), "%s", error.c_str());
      return false;
    }
    // 输出格式跟随输入：pcd 输入只写 PCD，其余（ply / obj）写 PLY
    output_format_ = source_format == CloudFormat::kPcd ? CloudFormat::kPcd : CloudFormat::kPly;
    RCLCPP_INFO(
      this->get_logger(), "文件模式：source=%zu 点（%s），target=%zu 点，输出格式 %s",
      static_cast<std::size_t>(source.cols()), cloud_format_name(source_format),
      static_cast<std::size_t>(target.cols()), cloud_format_name(output_format_));

    const RegistrationResult result = register_clouds(
      source, source_normals, source_colors, target, target_normals, options_);
    if (!result.success) {
      RCLCPP_ERROR(this->get_logger(), "配准失败：%s", result.message.c_str());
      return false;
    }

    RCLCPP_INFO(
      this->get_logger(), "配准完成：method=%s，iterations=%d，耗时 %.3f s",
      method_name(result.method), result.iterations, result.duration);
    RCLCPP_INFO_STREAM(this->get_logger(), "结果变换（原始坐标）：\n" << result.transform);

    if (!out_dir_.empty()) {
      std::string save_error;
      if (save_result(result, out_dir_, output_format_, &save_error)) {
        const std::string stem = "m" + std::to_string(static_cast<int>(result.method));
        RCLCPP_INFO(
          this->get_logger(), "结果已写出：%s/%strans.txt、%s/%sreg_pc.%s",
          out_dir_.c_str(), stem.c_str(), out_dir_.c_str(), stem.c_str(),
          cloud_format_name(output_format_));
      } else {
        RCLCPP_WARN(this->get_logger(), "结果写出失败：%s", save_error.c_str());
      }
    }

    if (publish_result_) {
      std_msgs::msg::Header header;
      header.frame_id = frame_id_.empty() ? "map" : frame_id_;
      header.stamp = this->now();
      const std::string child_frame_id = child_frame_id_.empty() ? "source" : child_frame_id_;
      publish_result(result, header, child_frame_id);
    }
    return true;
  }

private:
  // ---------------- 参数声明 ----------------

  /// Foxy 的 declare_parameter 不接受字符串描述，这里统一包成 ParameterDescriptor，
  /// 这样 ros2 param describe 里也能看到中文说明。
  template<typename T>
  void declare(const std::string & name, const T & default_value, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    this->declare_parameter<T>(name, default_value, descriptor);
  }

  void declare_parameters()
  {
    declare<int>(
      "method", kDefaultMethod,
      "配准方法编号：0=ICP 1=AA-ICP 2=FICP 3=RICP 4=点到面ICP 5=鲁棒点到面ICP 6=SparseICP 7=Sparse点到面");
    declare<int>("max_icp", kDefaultMaxIcp, "最大迭代次数");
    declare<double>("stop", kDefaultStop, "收敛阈值：相邻两次变换的差范数小于该值即停止");
    declare<int>("anderson_m", kDefaultAndersonM, "Anderson 加速度的历史窗口长度 m");
    declare<double>("nu_begin_k", kDefaultNuBeginK, "鲁棒核起始带宽系数 nu_begin = k * median");
    declare<double>("nu_end_k", kDefaultNuEndK, "鲁棒核终止带宽系数 nu_end = k * median");
    declare<double>("nu_alpha", kDefaultNuAlpha, "鲁棒核带宽的收紧系数");
    declare<double>("sparse_p", kDefaultSparseP, "Sparse ICP 的 Lp 范数 p");
    declare<bool>("center_align", true, "是否对点云做去均值（推荐开启，与上游默认一致）");
    declare<bool>("print_energy", false, "是否逐次迭代打印能量");
    declare<bool>("verbose", true, "是否打印缩放系数等上游风格的中间信息");

    declare<bool>("use_init", false, "是否使用初值变换");
    declare<std::string>("init_trans_file", "", "初值变换文件（4x4 文本），优先级高于 init_trans");
    declare<std::vector<double>>(
      "init_trans", std::vector<double>{},
      "初值变换，16 个数按行主序排列（原始坐标系、平移为原单位）");

    declare<std::string>("source_file", "", "文件模式：源点云（.ply/.obj），非空时进入文件模式");
    declare<std::string>("target_file", "", "文件模式：目标点云（.ply/.obj）");
    declare<std::string>("out_dir", "", "文件模式：结果输出目录，空表示不落盘");

    declare<std::string>("source_topic", "/fricp/source", "话题模式：源点云话题");
    declare<std::string>("target_topic", "/fricp/target", "话题模式：目标点云话题");
    declare<std::string>("registered_topic", "~/registered_cloud", "配准后源点云话题");
    declare<std::string>("transform_topic", "~/transform", "配准结果变换话题");
    declare<std::string>(
      "cloud_qos", "sensor_data",
      "话题模式的订阅 QoS：sensor_data / reliable / transient_local");
    declare<std::string>(
      "frame_id", "",
      "结果点云的坐标系，空则使用 target 的 frame（文件模式用 map）");
    declare<std::string>(
      "child_frame_id", "",
      "结果变换的子坐标系，空则使用 source 的 frame（文件模式用 source）");
    declare<bool>("publish_result", true, "是否发布配准结果点云与变换");
    declare<bool>("exit_after_run", true, "文件模式跑完后是否退出（false 则常驻）");
    declare<double>("shutdown_delay", 1.0, "文件模式发布结果后等待多久再退出（秒）");
    declare<bool>("auto_register", false, "话题模式是否每收到一帧 source 就自动配准");
  }

  // ---------------- 参数读取与校验 ----------------
  bool load_parameters()
  {
    const int method = get_parameter("method").as_int();
    if (!method_from_int(method, &options_.method)) {
      RCLCPP_ERROR(
        this->get_logger(),
        "参数 method=%d 非法，可选 0~7（%s）", method, "0=ICP 1=AA-ICP 2=FICP 3=RICP "
        "4=点到面ICP 5=鲁棒点到面ICP 6=SparseICP 7=Sparse点到面");
      return false;
    }
    options_.max_icp = static_cast<int>(get_parameter("max_icp").as_int());
    options_.stop = get_parameter("stop").as_double();
    options_.anderson_m = static_cast<int>(get_parameter("anderson_m").as_int());
    options_.nu_begin_k = get_parameter("nu_begin_k").as_double();
    options_.nu_end_k = get_parameter("nu_end_k").as_double();
    options_.nu_alpha = get_parameter("nu_alpha").as_double();
    options_.sparse_p = get_parameter("sparse_p").as_double();
    options_.center_align = get_parameter("center_align").as_bool();
    options_.print_energy = get_parameter("print_energy").as_bool();
    options_.verbose = get_parameter("verbose").as_bool();
    options_.use_init = get_parameter("use_init").as_bool();

    if (options_.max_icp <= 0) {
      RCLCPP_ERROR(this->get_logger(), "参数 max_icp 必须大于 0");
      return false;
    }
    if (options_.nu_begin_k <= 0.0 || options_.nu_end_k <= 0.0 || options_.nu_alpha <= 0.0) {
      RCLCPP_ERROR(this->get_logger(), "参数 nu_begin_k / nu_end_k / nu_alpha 必须大于 0");
      return false;
    }
    if (options_.sparse_p <= 0.0 || options_.sparse_p >= 2.0) {
      RCLCPP_ERROR(this->get_logger(), "参数 sparse_p 必须在 (0, 2) 区间内");
      return false;
    }

    init_trans_file_ = get_parameter("init_trans_file").as_string();
    init_trans_values_ = get_parameter("init_trans").as_double_array();
    if (!init_trans_values_.empty() && init_trans_values_.size() != 16) {
      RCLCPP_ERROR(
        this->get_logger(), "参数 init_trans 需要 16 个数（4x4 行主序），当前 %zu 个",
        init_trans_values_.size());
      return false;
    }

    source_file_ = get_parameter("source_file").as_string();
    target_file_ = get_parameter("target_file").as_string();
    out_dir_ = get_parameter("out_dir").as_string();
    exit_after_run_ = get_parameter("exit_after_run").as_bool();
    shutdown_delay_ = get_parameter("shutdown_delay").as_double();

    source_topic_ = get_parameter("source_topic").as_string();
    target_topic_ = get_parameter("target_topic").as_string();
    registered_topic_ = get_parameter("registered_topic").as_string();
    transform_topic_ = get_parameter("transform_topic").as_string();
    cloud_qos_ = get_parameter("cloud_qos").as_string();
    frame_id_ = get_parameter("frame_id").as_string();
    child_frame_id_ = get_parameter("child_frame_id").as_string();
    publish_result_ = get_parameter("publish_result").as_bool();
    auto_register_ = get_parameter("auto_register").as_bool();

    if (!source_file_.empty() && target_file_.empty()) {
      RCLCPP_ERROR(this->get_logger(), "只给了 source_file，文件模式需要同时给出 target_file");
      return false;
    }
    if (!target_file_.empty() && source_file_.empty()) {
      RCLCPP_ERROR(this->get_logger(), "只给了 target_file，文件模式需要同时给出 source_file");
      return false;
    }
    if (needs_target_normals_ && !options_.center_align) {
      // 只是提示，不阻止运行
      RCLCPP_DEBUG(this->get_logger(), "center_align=false：不做去均值，直接按缩放坐标求解");
    }

    RCLCPP_INFO(
      this->get_logger(),
      "参数：method=%d(%s) max_icp=%d stop=%g anderson_m=%d nu=[%g -> %g] alpha=%g "
      "sparse_p=%g center_align=%d",
      static_cast<int>(options_.method), method_name(options_.method), options_.max_icp,
      options_.stop, options_.anderson_m, options_.nu_begin_k, options_.nu_end_k,
      options_.nu_alpha, options_.sparse_p, static_cast<int>(options_.center_align));
    return true;
  }

  /// 初值变换：文件优先，其次 16 个数的参数；都没给但 use_init=true 则报错
  bool resolve_init_transform()
  {
    if (!options_.use_init) {
      options_.init_trans = Eigen::Matrix4d::Identity();
      return true;
    }
    if (!init_trans_file_.empty()) {
      std::string error;
      if (!read_transform_file(init_trans_file_, &options_.init_trans, &error)) {
        RCLCPP_ERROR(this->get_logger(), "%s", error.c_str());
        return false;
      }
      RCLCPP_INFO_STREAM(
        this->get_logger(),
        "使用初值变换文件 " << init_trans_file_ << "：\n" << options_.init_trans);
      return true;
    }
    if (init_trans_values_.size() == 16) {
      for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
          options_.init_trans(row, col) = init_trans_values_[static_cast<std::size_t>(row * 4 + col)];
        }
      }
      RCLCPP_INFO_STREAM(this->get_logger(), "使用参数 init_trans：\n" << options_.init_trans);
      return true;
    }
    RCLCPP_ERROR(
      this->get_logger(),
      "use_init=true 但既没有给 init_trans_file，也没有给 16 个数的 init_trans");
    return false;
  }

  // ---------------- 接口创建 ----------------
  bool create_interfaces()
  {
    mode_ = (!source_file_.empty() && !target_file_.empty()) ? Mode::kFiles : Mode::kTopics;

    const auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      registered_topic_, latched_qos);
    transform_pub_ = this->create_publisher<geometry_msgs::msg::TransformStamped>(
      transform_topic_, latched_qos);

    if (mode_ == Mode::kFiles) {
      RCLCPP_INFO(
        this->get_logger(), "文件模式：source=%s target=%s out_dir=%s",
        source_file_.c_str(), target_file_.c_str(), out_dir_.empty() ? "(不落盘)" : out_dir_.c_str());
      return true;
    }

    RCLCPP_INFO(
      this->get_logger(), "话题模式：source=%s target=%s，服务 ~/register 触发配准",
      source_topic_.c_str(), target_topic_.c_str());

    rclcpp::QoS subscription_qos(rclcpp::KeepLast(5));
    if (cloud_qos_ == "sensor_data") {
      subscription_qos = rclcpp::SensorDataQoS();
    } else if (cloud_qos_ == "reliable") {
      subscription_qos.reliable();
    } else if (cloud_qos_ == "transient_local") {
      subscription_qos.reliable().transient_local();
    } else {
      RCLCPP_WARN(
        this->get_logger(), "未知的 cloud_qos=%s，按 sensor_data 处理", cloud_qos_.c_str());
      subscription_qos = rclcpp::SensorDataQoS();
    }

    sub_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    reg_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = sub_group_;
    source_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      source_topic_, subscription_qos,
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {on_source(msg);},
      sub_options);
    target_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      target_topic_, subscription_qos,
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {on_target(msg);},
      sub_options);

    register_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "~/register",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr request,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        (void)request;
        handle_register(response);
      },
      rmw_qos_profile_services_default, reg_group_);

    if (auto_register_) {
      auto_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50),
        [this]() {auto_register_tick();}, reg_group_);
      RCLCPP_INFO(this->get_logger(), "auto_register=true：每收到一帧 source 自动配准一次");
    }
    return true;
  }

  // ---------------- 话题回调 ----------------
  void on_source(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    Eigen::Matrix3Xd points;
    Eigen::Matrix3Xd normals;
    std::string error;
    if (!cloud2_to_matrices(*msg, &points, &normals, &error)) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "source 点云转换失败：%s", error.c_str());
      return;
    }
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      source_points_ = points;
      source_normals_ = normals;
      source_header_ = msg->header;
      has_source_ = true;
    }
    RCLCPP_INFO(
      this->get_logger(), "收到 source：%zu 点（frame=%s）",
      static_cast<std::size_t>(points.cols()), msg->header.frame_id.c_str());
    if (auto_register_) {
      pending_auto_.store(true);
    }
  }

  void on_target(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    Eigen::Matrix3Xd points;
    Eigen::Matrix3Xd normals;
    std::string error;
    if (!cloud2_to_matrices(*msg, &points, &normals, &error)) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "target 点云转换失败：%s", error.c_str());
      return;
    }
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      target_points_ = points;
      target_normals_ = normals;
      target_header_ = msg->header;
      has_target_ = true;
    }
    RCLCPP_INFO(
      this->get_logger(), "收到 target：%zu 点（frame=%s）",
      static_cast<std::size_t>(points.cols()), msg->header.frame_id.c_str());
  }

  /// 配准一次（服务回调与自动配准共用）。调用方需自行持有 reg_mutex_
  void handle_register(const std_srvs::srv::Trigger::Response::SharedPtr & response)
  {
    Eigen::Matrix3Xd source;
    Eigen::Matrix3Xd source_normals;
    Eigen::Matrix3Xd target;
    Eigen::Matrix3Xd target_normals;
    std_msgs::msg::Header source_header;
    std_msgs::msg::Header target_header;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (!has_source_ || !has_target_) {
        response->success = false;
        response->message = !has_source_ ? "尚未收到 source 点云" : "尚未收到 target 点云";
        RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
        return;
      }
      source = source_points_;
      source_normals = source_normals_;
      target = target_points_;
      target_normals = target_normals_;
      source_header = source_header_;
      target_header = target_header_;
    }

    const RegistrationResult result = register_clouds(
      source, source_normals, Eigen::Matrix3Xd(), target, target_normals, options_);
    if (!result.success) {
      response->success = false;
      response->message = "配准失败：" + result.message;
      RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
      return;
    }

    if (publish_result_) {
      std_msgs::msg::Header header;
      header.frame_id = !frame_id_.empty() ? frame_id_ :
        (!target_header.frame_id.empty() ? target_header.frame_id : "map");
      if (source_header.stamp.sec == 0 && source_header.stamp.nanosec == 0) {
        header.stamp = this->now();
      } else {
        header.stamp = source_header.stamp;  // 沿用 source 的时间戳，方便与其它传感器对齐
      }
      const std::string child_frame_id = !child_frame_id_.empty() ? child_frame_id_ :
        (!source_header.frame_id.empty() ? source_header.frame_id : "source");
      publish_result(result, header, child_frame_id);
    }

    if (!out_dir_.empty()) {
      std::string save_error;
      if (!save_result(result, out_dir_, output_format_, &save_error)) {
        RCLCPP_WARN(this->get_logger(), "结果写出失败：%s", save_error.c_str());
      }
    }

    char buffer[256];
    std::snprintf(
      buffer, sizeof(buffer),
      "配准成功：method=%s，iterations=%d，耗时 %.3f s，平移 [%.6f, %.6f, %.6f]",
      method_name(result.method), result.iterations, result.duration,
      result.transform(0, 3), result.transform(1, 3), result.transform(2, 3));
    response->success = true;
    response->message = buffer;
    RCLCPP_INFO(this->get_logger(), "%s", buffer);
  }

  void auto_register_tick()
  {
    if (!pending_auto_.exchange(false)) {
      return;
    }
    std::unique_lock<std::mutex> lock(reg_mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
      RCLCPP_DEBUG(this->get_logger(), "上一次配准还没结束，跳过这一帧");
      return;
    }
    auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
    handle_register(response);
  }

  void publish_result(
    const RegistrationResult & result, const std_msgs::msg::Header & header,
    const std::string & child_frame_id)
  {
    cloud_pub_->publish(matrices_to_cloud2(result.registered, result.registered_normals, header));
    transform_pub_->publish(transform_to_msg(result.transform, header, child_frame_id));
  }

  // ---------------- 成员 ----------------
  bool valid_ = false;
  Mode mode_ = Mode::kTopics;
  RegistrationOptions options_;

  std::string source_file_;
  std::string target_file_;
  std::string out_dir_;
  bool exit_after_run_ = true;
  double shutdown_delay_ = 1.0;

  std::string source_topic_;
  std::string target_topic_;
  std::string registered_topic_;
  std::string transform_topic_;
  std::string cloud_qos_;
  std::string frame_id_;
  std::string child_frame_id_;
  bool publish_result_ = true;
  bool auto_register_ = false;

  std::string init_trans_file_;
  std::vector<double> init_trans_values_;
  bool needs_target_normals_ = false;
  CloudFormat output_format_ = CloudFormat::kPly;

  std::mutex data_mutex_;
  Eigen::Matrix3Xd source_points_;
  Eigen::Matrix3Xd source_normals_;
  Eigen::Matrix3Xd target_points_;
  Eigen::Matrix3Xd target_normals_;
  std_msgs::msg::Header source_header_;
  std_msgs::msg::Header target_header_;
  bool has_source_ = false;
  bool has_target_ = false;

  std::mutex reg_mutex_;
  std::atomic<bool> pending_auto_{false};

  rclcpp::CallbackGroup::SharedPtr sub_group_;
  rclcpp::CallbackGroup::SharedPtr reg_group_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr source_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr target_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr register_srv_;
  rclcpp::TimerBase::SharedPtr auto_timer_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr transform_pub_;
};

}  // namespace fast_robust_icp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<fast_robust_icp::FricpNode>();
  if (!node->valid()) {
    RCLCPP_ERROR(node->get_logger(), "节点初始化失败，退出");
    rclcpp::shutdown();
    return 1;
  }

  if (node->mode() == fast_robust_icp::FricpNode::Mode::kFiles) {
    const bool ok = node->run_file_mode();
    if (!node->exit_after_run()) {
      // 常驻：保留 latched 结果，也方便事后重新查询参数
      rclcpp::executors::MultiThreadedExecutor executor;
      executor.add_node(node);
      executor.spin();
    } else {
      // 等待一会儿，让 transient_local 的结果被 rviz 等订阅者收到
      const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(std::max(0.0, node->shutdown_delay())));
      while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }
    rclcpp::shutdown();
    return ok ? 0 : 2;
  }

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
