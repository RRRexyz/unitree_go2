// 回环结果批量精配准节点。
//
// 输入：btc_desc 的 loop_result.csv（每行是一条回环：query_id,cand_id,score,tx,ty,tz,yaw）
// 目标：把每条回环给出的粗位姿当初值，用 fast_robust_icp 的鲁棒 ICP 精配准，
//       对每个查询帧输出一个精度更高的位姿（T_map<-lidar）。
//
// 分工：
//   relocalization.h / .cpp  先验地图、子图裁剪、配准、质量评估、兜底（纯 C++，无 ROS）
//   本文件                   参数声明、批处理调度、进度打印、结果落盘
//
// 用法（参数全部来自 launch）：
//   ros2 launch fast_robust_icp fricp_reloc.launch.py \
//       loop_csv:=... map_pcd_dir:=... map_pose_file:=... \
//       query_pcd_dir:=... output_csv:=...

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "fast_robust_icp/registration.h"
#include "fast_robust_icp/relocalization.h"

namespace fast_robust_icp
{
namespace
{

/// dir + "/%06d.pcd"
std::string frame_path(const std::string & dir, int index)
{
  char name[64];
  std::snprintf(name, sizeof(name), "%06d.pcd", index);
  if (dir.empty()) {
    return std::string(name);
  }
  const char last = dir[dir.size() - 1];
  return (last == '/' || last == '\\') ? dir + name : dir + "/" + name;
}

/// 去掉点云里的 NaN/Inf（雷达有遮挡时偶尔会出现）
Eigen::Matrix3Xd drop_non_finite(const Eigen::Matrix3Xd & points)
{
  Eigen::Matrix3Xd buffer(3, points.cols());
  int count = 0;
  for (int i = 0; i < points.cols(); ++i) {
    if (!points.col(i).allFinite()) {
      continue;
    }
    buffer.col(count++) = points.col(i);
  }
  return buffer.leftCols(count);
}

class FricpRelocNode : public rclcpp::Node
{
public:
  FricpRelocNode()
  : rclcpp::Node("fricp_reloc_node")
  {
    declare_parameters();
    load_parameters();
  }

  /// 跑完整批处理，返回进程退出码（0 表示没有硬性错误）
  int run();

private:
  // ---- 参数 ----
  template<typename T>
  void declare(const std::string & name, const T & value, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    this->declare_parameter<T>(name, value, descriptor);
  }

  void declare_parameters();
  void load_parameters();

  /// 按 csv_mode 把一条回环换算成初值位姿
  Eigen::Matrix4d initial_pose(const LoopRecord & record, int map_frame_count) const;

  // ---- 参数成员 ----
  std::string loop_csv_;
  std::string map_pcd_dir_;
  std::string map_pose_file_;
  std::string query_pcd_dir_;
  std::string output_csv_;
  std::string out_trans_dir_;
  std::string csv_mode_;

  RelocOptions options_;
  int max_queries_ = 0;
  int max_candidates_ = 4;
  bool save_transforms_ = false;

  // ---- 运行期数据 ----
  std::vector<Eigen::Matrix4d> map_poses_;    ///< 候选帧位姿（csv_mode=compose 时要用）
};

void FricpRelocNode::declare_parameters()
{
  declare<std::string>("loop_csv", "", "回环结果 CSV（btc_desc_query 的输出）");
  declare<std::string>("map_pcd_dir", "", "先验地图（建库序列）的 PCD 目录，文件名是 6 位序号");
  declare<std::string>("map_pose_file", "", "建库序列的 pose.txt（每行 时间戳 x y z qx qy qz qw）");
  declare<std::string>("query_pcd_dir", "", "查询帧的 PCD 目录（与 loop_csv 的 query_id 对应）");
  declare<std::string>("output_csv", "", "精配准结果 CSV 输出路径");
  declare<std::string>("out_trans_dir", "",
    "每帧 4x4 变换 txt 的输出目录，空表示不落盘（需要 save_transforms=true）");
  declare<std::string>("csv_mode", "absolute",
    "回环位姿语义：absolute=tx ty tz yaw 就是 T_map<-lidar；"
    "compose=把它当成 T_cand<-query，与候选帧位姿复合得到初值");

  declare<double>("voxel_leaf", 0.3, "先验地图体素边长（米）");
  declare<double>("submap_radius", 20.0, "局部子图半径（米）：以初值为中心裁取配准目标");
  declare<double>("submap_z_half", 20.0, "局部子图 z 方向半高（米）");
  declare<double>("source_radius", 20.0,
    "查询帧裁剪半径（米），建议略小于 submap_radius，让源点都有目标点覆盖");
  declare<int>("normal_k", 10, "法向估计的邻域点数");

  declare<int>("method", 5,
    "配准方法：0=ICP 1=AA-ICP 2=FICP 3=RICP 4=点到面ICP 5=鲁棒点到面ICP 6=SparseICP "
    "7=Sparse点到面（默认 5=RPPL：鲁棒核 + 点到面，配合本节点自行估计的目标法向）");
  declare<int>("max_icp", 50, "最大迭代次数");
  declare<double>("stop", 1e-5, "收敛阈值：相邻两次变换之差的范数小于该值即停止");
  declare<int>("anderson_m", 5, "Anderson 加速度的历史窗口长度 m");
  declare<double>("nu_begin_k", 3.0, "鲁棒核起始带宽系数");
  declare<double>("nu_end_k", 1.0 / (3.0 * 1.7320508075688772), "鲁棒核终止带宽系数");
  declare<double>("nu_alpha", 0.5, "鲁棒核带宽收紧系数");
  declare<double>("sparse_p", 0.4, "Sparse ICP 的 Lp 范数 p，取值 (0, 2)");
  declare<bool>("center_align", true, "是否对点云去均值");
  declare<bool>("print_energy", false, "是否逐次迭代打印能量");
  declare<bool>("verbose", true, "是否打印配准过程的中间信息");

  declare<double>("eval_inlier_dist", 0.3,
    "内点判定距离（米）：精配准后的点落在先验地图该距离内算内点");
  declare<double>("eval_trim_ratio", 0.7, "计算 RMSE 时只用距离最小的这一比例点");
  declare<double>("accept_fitness", 0.25, "内点率门限，低于它认为配准失败");
  declare<double>("accept_rmse", 0.60,
    "截尾 RMSE 门限（米）：先验地图按体素降采样，点间距本身就有 0.3 m 量级");

  declare<bool>("enable_fallback", false,
    "质量不达标时是否再做一次更大范围的局部多假设兜底（refine_seed 已覆盖，一般不用）");
  declare<double>("fallback_xy", 3.0, "兜底搜索的 xy 扰动幅度（米）");
  declare<double>("fallback_z", 2.0, "兜底搜索的 z 扰动幅度（米）");
  declare<double>("fallback_yaw_deg", 15.0, "兜底搜索的 yaw 扰动幅度（度）");
  declare<int>("fallback_keep", 2, "兜底粗搜后保留几个假设做完整 ICP");

  declare<double>("max_shift_xy", 8.0,
    "允许的最大 xy 修正量（米）：回环粗位姿只有米级精度，精配准超过这个幅度说明滑到重复结构上了");
  declare<double>("max_shift_z", 4.0, "允许的最大 z 修正量（米）");
  declare<double>("max_shift_yaw_deg", 25.0, "允许的最大航向修正量（度）");
  declare<bool>("keep_init_if_worse", true, "精配准后内点率反而变差时，是否保留 CSV 初值");

  declare<bool>("refine_seed", true,
    "是否在 ICP 前先做初值邻域小范围搜索（回环粗位姿的误差主要在 z 与几度航向）");
  declare<double>("seed_xy", 1.5, "邻域搜索的 xy 幅度（米）");
  declare<double>("seed_xy_step", 0.5, "邻域搜索的 xy 步长（米）");
  declare<double>("seed_z", 1.5, "邻域搜索的 z 幅度（米）");
  declare<double>("seed_z_step", 0.25, "邻域搜索的 z 步长（米）");
  declare<double>("seed_yaw_deg", 6.0, "邻域搜索的航向幅度（度）");
  declare<double>("seed_yaw_step", 2.0, "邻域搜索的航向步长（度）");
  declare<int>("seed_points", 1500, "邻域搜索打分时最多使用的查询点数");
  declare<double>("seed_min_gain", 0.01, "种子内点率比初值高出多少才采纳");

  declare<double>("max_refine_shift_xy", 1.0,
    "ICP 相对起点允许的最大 xy 修正（米），超过就保留邻域细化结果");
  declare<double>("max_refine_shift_z", 1.0, "ICP 相对起点允许的最大 z 修正（米）");
  declare<double>("max_refine_yaw_deg", 3.0, "ICP 相对起点允许的最大航向修正（度）");

  declare<int>("max_queries", 0, "最多处理多少个查询帧，0 表示全部（调试用）");
  declare<int>("max_candidates", 4, "同一查询帧最多试几条回环，0 表示不限");
  declare<bool>("save_transforms", false, "是否把每帧的 4x4 变换写到 out_trans_dir");
}

void FricpRelocNode::load_parameters()
{
  loop_csv_ = get_parameter("loop_csv").as_string();
  map_pcd_dir_ = get_parameter("map_pcd_dir").as_string();
  map_pose_file_ = get_parameter("map_pose_file").as_string();
  query_pcd_dir_ = get_parameter("query_pcd_dir").as_string();
  output_csv_ = get_parameter("output_csv").as_string();
  out_trans_dir_ = get_parameter("out_trans_dir").as_string();
  csv_mode_ = get_parameter("csv_mode").as_string();

  options_.voxel_leaf = get_parameter("voxel_leaf").as_double();
  options_.submap_radius = get_parameter("submap_radius").as_double();
  options_.submap_z_half = get_parameter("submap_z_half").as_double();
  options_.source_radius = get_parameter("source_radius").as_double();
  options_.normal_k = static_cast<int>(get_parameter("normal_k").as_int());

  options_.eval_inlier_dist = get_parameter("eval_inlier_dist").as_double();
  options_.eval_trim_ratio = get_parameter("eval_trim_ratio").as_double();
  options_.accept_fitness = get_parameter("accept_fitness").as_double();
  options_.accept_rmse = get_parameter("accept_rmse").as_double();

  options_.enable_fallback = get_parameter("enable_fallback").as_bool();
  options_.fallback_xy = get_parameter("fallback_xy").as_double();
  options_.fallback_z = get_parameter("fallback_z").as_double();
  options_.fallback_yaw_deg = get_parameter("fallback_yaw_deg").as_double();
  options_.fallback_keep = static_cast<int>(get_parameter("fallback_keep").as_int());

  options_.max_shift_xy = get_parameter("max_shift_xy").as_double();
  options_.max_shift_z = get_parameter("max_shift_z").as_double();
  options_.max_shift_yaw_deg = get_parameter("max_shift_yaw_deg").as_double();
  options_.keep_init_if_worse = get_parameter("keep_init_if_worse").as_bool();

  options_.refine_seed = get_parameter("refine_seed").as_bool();
  options_.seed_xy = get_parameter("seed_xy").as_double();
  options_.seed_xy_step = get_parameter("seed_xy_step").as_double();
  options_.seed_z = get_parameter("seed_z").as_double();
  options_.seed_z_step = get_parameter("seed_z_step").as_double();
  options_.seed_yaw_deg = get_parameter("seed_yaw_deg").as_double();
  options_.seed_yaw_step = get_parameter("seed_yaw_step").as_double();
  options_.seed_points = static_cast<int>(get_parameter("seed_points").as_int());
  options_.seed_min_gain = get_parameter("seed_min_gain").as_double();

  options_.max_refine_shift_xy = get_parameter("max_refine_shift_xy").as_double();
  options_.max_refine_shift_z = get_parameter("max_refine_shift_z").as_double();
  options_.max_refine_yaw_deg = get_parameter("max_refine_yaw_deg").as_double();

  max_queries_ = static_cast<int>(get_parameter("max_queries").as_int());
  max_candidates_ = static_cast<int>(get_parameter("max_candidates").as_int());
  save_transforms_ = get_parameter("save_transforms").as_bool();

  RegistrationOptions & registration = options_.registration;
  registration.method = Method::RPPL;
  const int method_value = static_cast<int>(get_parameter("method").as_int());
  if (!method_from_int(method_value, &registration.method)) {
    RCLCPP_WARN(get_logger(), "参数 method=%d 不在 0~7 之间，改用默认的 RPPL", method_value);
    registration.method = Method::RPPL;
  }
  registration.max_icp = static_cast<int>(get_parameter("max_icp").as_int());
  registration.stop = get_parameter("stop").as_double();
  registration.anderson_m = static_cast<int>(get_parameter("anderson_m").as_int());
  registration.nu_begin_k = get_parameter("nu_begin_k").as_double();
  registration.nu_end_k = get_parameter("nu_end_k").as_double();
  registration.nu_alpha = get_parameter("nu_alpha").as_double();
  registration.sparse_p = get_parameter("sparse_p").as_double();
  registration.center_align = get_parameter("center_align").as_bool();
  registration.print_energy = get_parameter("print_energy").as_bool();
  registration.verbose = get_parameter("verbose").as_bool();
  options_.verbose = get_parameter("verbose").as_bool();
}

Eigen::Matrix4d FricpRelocNode::initial_pose(const LoopRecord & record, int map_frame_count) const
{
  static const Eigen::Matrix4d kIdentity = Eigen::Matrix4d::Identity();

  if (csv_mode_ != "compose") {
    return record.pose();
  }

  // compose：回环给的是 T_cand<-query，用候选帧位姿复合出 T_map<-query
  if (record.cand_id < 0 || record.cand_id >= map_frame_count) {
    RCLCPP_WARN(
      get_logger(), "候选帧 %d 超出位姿文件范围（共 %d 帧），本条回环退回绝对位姿语义",
      record.cand_id, map_frame_count);
    return record.pose();
  }
  const Eigen::Matrix4d & candidate = map_poses_[static_cast<std::size_t>(record.cand_id)];
  return candidate * record.pose();
}

int FricpRelocNode::run()
{
  if (loop_csv_.empty() || map_pcd_dir_.empty() || map_pose_file_.empty() ||
    query_pcd_dir_.empty() || output_csv_.empty())
  {
    RCLCPP_ERROR(
      get_logger(),
      "缺少必需参数：loop_csv / map_pcd_dir / map_pose_file / query_pcd_dir / output_csv");
    return 1;
  }
  if (csv_mode_ != "absolute" && csv_mode_ != "compose") {
    RCLCPP_ERROR(get_logger(), "参数 csv_mode 只能是 absolute 或 compose，实际为 '%s'",
      csv_mode_.c_str());
    return 1;
  }
  if (options_.voxel_leaf <= 0.0 || options_.submap_radius <= 0.0 ||
    options_.source_radius <= 0.0)
  {
    RCLCPP_ERROR(get_logger(), "voxel_leaf / submap_radius / source_radius 必须大于 0");
    return 1;
  }
  if (options_.normal_k < 3) {
    RCLCPP_ERROR(get_logger(), "参数 normal_k 必须 >= 3");
    return 1;
  }
  if (save_transforms_ && out_trans_dir_.empty()) {
    RCLCPP_ERROR(get_logger(), "save_transforms=true 时必须给 out_trans_dir");
    return 1;
  }

  // ---- 回环结果 ----
  std::vector<LoopRecord> records;
  std::string error;
  if (!read_loop_csv(loop_csv_, &records, &error)) {
    RCLCPP_ERROR(get_logger(), "%s", error.c_str());
    return 1;
  }

  // 按 query_id 分组，保持文件里的出现顺序
  std::vector<int> query_order;
  std::map<int, std::vector<std::size_t>> grouped;
  for (std::size_t i = 0; i < records.size(); ++i) {
    const int query_id = records[i].query_id;
    if (grouped.find(query_id) == grouped.end()) {
      query_order.push_back(query_id);
    }
    grouped[query_id].push_back(i);
  }
  if (max_queries_ > 0 && static_cast<int>(query_order.size()) > max_queries_) {
    query_order.resize(static_cast<std::size_t>(max_queries_));
  }

  // ---- compose 模式需要的位姿 ----
  if (csv_mode_ == "compose") {
    if (!read_pose_file(map_pose_file_, &map_poses_, &error)) {
      RCLCPP_ERROR(get_logger(), "%s", error.c_str());
      return 1;
    }
  }

  // ---- 先验地图 ----
  const auto map_begin = std::chrono::steady_clock::now();
  Relocalizer relocalizer(options_);
  if (!relocalizer.build_map(map_pcd_dir_, map_pose_file_, &error)) {
    RCLCPP_ERROR(get_logger(), "%s", error.c_str());
    return 1;
  }
  const double map_seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - map_begin).count();
  RCLCPP_INFO(
    get_logger(), "先验地图就绪：%zu 点（体素 %.2f m），耗时 %.2f s；配准方法 %s",
    relocalizer.map_point_count(), options_.voxel_leaf, map_seconds,
    method_name(options_.registration.method));

  // ---- 输出 CSV ----
  std::ofstream csv(output_csv_);
  if (!csv.is_open()) {
    RCLCPP_ERROR(get_logger(), "无法写入输出 CSV: %s", output_csv_.c_str());
    return 1;
  }
  csv << reloc_csv_header();
  csv.flush();

  // ---- 逐帧精配准 ----
  const auto begin = std::chrono::steady_clock::now();
  int done = 0;
  int ok_count = 0;
  int bad_count = 0;       ///< 出了结果但没达到质量门限
  int skipped_count = 0;   ///< 所有候选都配准失败，没能出结果
  int missing_count = 0;   ///< 查询点云读不到
  double fitness_sum = 0.0;
  double ms_sum = 0.0;
  int fallback_count = 0;

  const int total = static_cast<int>(query_order.size());
  for (int index = 0; index < total; ++index) {
    const int query_id = query_order[static_cast<std::size_t>(index)];
    const std::vector<std::size_t> & candidates = grouped[query_id];

    const std::string pcd_path = frame_path(query_pcd_dir_, query_id);
    Eigen::Matrix3Xd query_points(3, 0);
    Eigen::Matrix3Xd normals(3, 0);
    Eigen::Matrix3Xd colors(3, 0);
    std::string read_error;
    if (!read_point_cloud(pcd_path, &query_points, &normals, &colors, &read_error)) {
      RCLCPP_WARN(get_logger(), "跳过查询帧 %d：%s", query_id, read_error.c_str());
      ++missing_count;
      continue;
    }
    query_points = drop_non_finite(query_points);

    // 同一查询帧的多条回环全试一遍，取质量最好的
    RelocResult best;
    bool has_best = false;
    std::string last_error;

    const int candidate_limit = max_candidates_ > 0 ?
      std::min<int>(max_candidates_, static_cast<int>(candidates.size())) :
      static_cast<int>(candidates.size());

    for (int k = 0; k < candidate_limit; ++k) {
      const LoopRecord & record = records[candidates[static_cast<std::size_t>(k)]];
      const Eigen::Matrix4d init = initial_pose(record, static_cast<int>(map_poses_.size()));

      RelocResult result;
      result.query_id = record.query_id;
      result.cand_id = record.cand_id;
      result.score = record.score;
      result.init = init;

      std::string reloc_error;
      const bool solved = relocalizer.relocalize(query_points, init, &result, &reloc_error);
      if (!solved) {
        last_error = reloc_error;
        RCLCPP_WARN(
          get_logger(), "查询帧 %d / 候选 %d 配准失败：%s", record.query_id, record.cand_id,
          reloc_error.c_str());
        // 失败时也留一条记录：位姿退回初值，ok=0
        RelocResult fallback_result;
        fallback_result.query_id = record.query_id;
        fallback_result.cand_id = record.cand_id;
        fallback_result.score = record.score;
        fallback_result.init = init;
        fallback_result.transform = init;
        fallback_result.ok = false;
        fallback_result.note = reloc_error;
        if (!has_best) {
          best = fallback_result;
          has_best = true;
        }
        continue;
      }

      const bool better = !has_best ||
        (result.ok && !best.ok) ||
        (result.ok == best.ok && result.fitness > best.fitness) ||
        (result.ok == best.ok && result.fitness == best.fitness && result.rmse < best.rmse);
      if (better) {
        best = result;
        has_best = true;
      }
    }

    if (!has_best) {
      ++skipped_count;
      continue;
    }

    // ---- 输出 ----
    csv << reloc_csv_row(best) << '\n';
    csv.flush();

    if (save_transforms_) {
      char name[64];
      std::snprintf(name, sizeof(name), "%06dtrans.txt", best.query_id);
      const std::string trans_path =
        (out_trans_dir_.empty() || out_trans_dir_[out_trans_dir_.size() - 1] == '/') ?
        out_trans_dir_ + name : out_trans_dir_ + "/" + name;
      std::string write_error;
      if (!write_transform_file(trans_path, best.transform, &write_error)) {
        RCLCPP_WARN(get_logger(), "%s", write_error.c_str());
      }
    }

    ++done;
    if (best.ok) {
      ++ok_count;
    } else {
      ++bad_count;
    }
    if (best.used_fallback) {
      ++fallback_count;
    }
    fitness_sum += best.fitness;
    ms_sum += best.ms;

    std::string suffix;
    if (best.used_fallback) {
      suffix += "（兜底）";
    }
    if (!best.note.empty()) {
      suffix += "（" + best.note + "）";
    }

    RCLCPP_INFO(
      get_logger(),
      "[%d/%d] 查询 %d 候选 %d：%s fitness=%.3f（初值 %.3f）rmse=%.3f m，修正 %.2f m / %.1f°，"
      "%d 次迭代，%.0f ms%s",
      index + 1, total, best.query_id, best.cand_id, best.ok ? "成功" : "未达门限",
      best.fitness, best.fitness_init, best.rmse, best.shift, best.shift_yaw_deg,
      best.iterations, best.ms, suffix.c_str());

    if (!last_error.empty() && !best.ok) {
      RCLCPP_DEBUG(get_logger(), "最近一次错误：%s", last_error.c_str());
    }
  }

  const double seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
  const double average_fitness = done > 0 ? fitness_sum / done : 0.0;
  const double average_ms = done > 0 ? ms_sum / done : 0.0;

  RCLCPP_INFO(
    get_logger(),
    "完成：%d/%d 帧出结果（成功 %d，未达门限 %d，兜底 %d，全部候选失败 %d，"
    "读点云失败 %d），平均内点率 %.3f，平均 %.0f ms/帧，总耗时 %.1f s",
    done, total, ok_count, bad_count, fallback_count, skipped_count, missing_count,
    average_fitness, average_ms, seconds);
  RCLCPP_INFO(get_logger(), "结果已写入 %s", output_csv_.c_str());

  return done > 0 ? 0 : 1;
}

}  // namespace
}  // namespace fast_robust_icp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  {
    auto node = std::make_shared<fast_robust_icp::FricpRelocNode>();
    code = node->run();
  }
  rclcpp::shutdown();
  return code;
}
