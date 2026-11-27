// 回环结果 -> 精配准：把 loop_result.csv 里的粗位姿当初值，用 fast_robust_icp 的
// 点到面 ICP 逐帧精配准，输出最终位姿（T_map<-lidar）及其质量。
//
// 这个文件只依赖 Eigen 与 registration.h，不含任何 ROS 代码，方便单独测试：
//   Relocalizer reloc(options);
//   reloc.build_map(map_pcd_dir, map_pose_file, &error);
//   reloc.relocalize(query_points, init_pose, &result, &error);
//
// 整体流程：
//   1) 先验地图：按位姿拼接建库帧，或直接读一份 map 系下的全局 PCD。
//      体素降采样后建 KD-tree（只做一次）；
//   2) 每帧：以初值为中心从全局地图里裁一小块局部子图，估法向作为目标；
//      把查询帧按初值变到 map 系、裁掉过远的点，作为源；
//   3) 从回环位姿直接做鲁棒或普通点到面 ICP，再用对全局地图的最近邻距离评估质量。

#ifndef FAST_ROBUST_ICP_RELOCALIZATION_H
#define FAST_ROBUST_ICP_RELOCALIZATION_H

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "fast_robust_icp/registration.h"

namespace fast_robust_icp
{

// ---------------------------------------------------------------------------
// 位姿与 CSV 读写
// ---------------------------------------------------------------------------

/// 取 4x4 变换的 yaw（度）
double yaw_from_matrix(const Eigen::Matrix4d & transform);

/// btc_desc 回环检测输出的一行（loop_result.csv）
/// 四元数 qx,qy,qz,qw 提供完整的旋转。
struct LoopRecord
{
  int query_id = -1;
  int cand_id = -1;
  double score = 0.0;
  double tx = 0.0;
  double ty = 0.0;
  double tz = 0.0;
  double qx = 0.0;
  double qy = 0.0;
  double qz = 0.0;
  double qw = 1.0;

  /// 由平移和四元数构造位姿。坐标系由调用方指定。
  Eigen::Matrix4d pose() const;
};

/// 读带可选表头的 11 列回环文件。跳过空行与 # 注释行。
bool read_loop_csv(
  const std::string & path,
  std::vector<LoopRecord> * records,
  std::string * error);

/// 读 pose.txt：每行 x y z qx qy qz qw，前面允许有一列时间戳/序号（本仓库的数据是 8 列）。
/// 返回的是每行的 T_map<-sensor（行序即帧号）。
bool read_pose_file(
  const std::string & path,
  std::vector<Eigen::Matrix4d> * poses,
  std::string * error);

/// 写 4x4 变换（行主序文本，与包内其它 m<method>trans.txt 一致）
bool write_transform_file(
  const std::string & path,
  const Eigen::Matrix4d & transform,
  std::string * error);

// ---------------------------------------------------------------------------
// 精配准
// ---------------------------------------------------------------------------

/// 单帧精配准的结果
struct RelocResult
{
  int query_id = -1;
  int cand_id = -1;
  double score = 0.0;                 ///< 回环检测原始打分（沿用，便于对照）
  bool ok = false;                    ///< 是否达到质量门限
  Eigen::Matrix4d init = Eigen::Matrix4d::Identity();       ///< 初值（CSV 给的）
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();  ///< 精配准后的位姿
  double fitness = 0.0;               ///< 内点率：落在先验地图 eval_inlier_dist 以内的点占比
  double rmse = 0.0;                  ///< 截尾 RMSE（米）
  double fitness_init = 0.0;          ///< 初值（CSV 位姿）本身的同口径内点率，便于判断精配准是否真的变好
  double rmse_init = 0.0;             ///< 初值本身的截尾 RMSE
  double fitness_solved = 0.0;        ///< ICP 自己给出的解的内点率（限幅回退前，便于诊断滑走程度）
  double rmse_solved = 0.0;           ///< ICP 自己给出的解的截尾 RMSE
  std::string source = "init";        ///< 最终位姿来源：icp / init
  double shift = 0.0;                 ///< 精配准相对初值的平移修正量（米）
  double shift_yaw_deg = 0.0;         ///< 精配准相对初值的航向修正量（度，带符号）
  int iterations = 0;
  double ms = 0.0;
  std::string note;                   ///< 失败原因等附加信息
};

/// 精配准参数
struct RelocOptions
{
  // ---- 先验地图与子图 ----
  /// 全局地图体素边长（米）。0.3 大致是 16 线雷达单帧点距的量级。
  double voxel_leaf = 0.3;
  /// 局部子图半径（米）：以初值为中心，取这么大范围内的地图点作为配准目标
  double submap_radius = 20.0;
  /// 局部子图 z 方向半高（米），避免把远处高楼/树冠都拉进来
  double submap_z_half = 20.0;
  /// 查询帧裁剪半径（米）：传感器系下超过该距离的点不参与配准。
  /// 建议小于 submap_radius，保证源点云落在目标覆盖范围内。
  double source_radius = 20.0;
  /// 法向估计的邻域点数
  int normal_k = 10;

  // ---- 配准 ----
  /// 支持 PPL 和 RPPL。Relocalizer 将查询点变换到回环位姿，再从单位增量直接配准。
  RegistrationOptions registration = [] {
    RegistrationOptions options;
    options.method = Method::RPPL;
    options.max_icp = 50;
    options.center_align = false;
    return options;
  }();

  // ---- 质量评估 ----
  /// 内点判定距离（米）
  double eval_inlier_dist = 0.3;
  /// 计算 RMSE 时只用距离最小的这一比例点（抑制地图没覆盖到的点）
  double eval_trim_ratio = 0.7;
  /// 内点率门限
  double accept_fitness = 0.25;
  /// 截尾 RMSE 门限（米）。先验地图按 0.3 m 体素降采样，点间距本身就有 0.3 m 量级，
  /// 所以门限不能按"厘米级"要求来定。
  double accept_rmse = 0.60;

  // ---- 修正量限幅（两组上限按每个方向取较小值）----
  /// 相对 BTC 初值的最大 xy 修正（米）。
  double max_shift_xy = 8.0;
  /// 允许的最大 z 修正（米）
  double max_shift_z = 4.0;
  /// 允许的最大航向修正（度）
  double max_shift_yaw_deg = 25.0;

  /// ICP 允许的最大 xy 修正（米）。
  double max_refine_shift_xy = 1.0;
  /// ICP 允许的最大 z 修正（米）
  double max_refine_shift_z = 1.0;
  /// ICP 允许的最大航向修正（度）
  double max_refine_yaw_deg = 3.0;

  // ---- 杂项 ----
  bool verbose = true;
};

/// 精配准结果 CSV 的表头行
std::string reloc_csv_header();

/// 把一条精配准结果格式化成一行 CSV（列见 reloc_csv_header）
std::string reloc_csv_row(const RelocResult & result);

class Relocalizer
{
public:
  explicit Relocalizer(const RelocOptions & options);
  ~Relocalizer();

  Relocalizer(const Relocalizer &) = delete;
  Relocalizer & operator=(const Relocalizer &) = delete;

  /// 构建先验地图：读 pcd_dir/%06d.pcd + pose_file，按位姿转到 map 系后体素降采样。
  bool build_map(
    const std::string & pcd_dir,
    const std::string & pose_file,
    std::string * error);

  /// 加载 map 系下的全局 PCD（单位为米），体素降采样并建立 KD-tree。
  bool load_map(const std::string & pcd_file, std::string * error);

  bool map_ready() const;

  /// 全局地图点数（体素降采样之后）
  std::size_t map_point_count() const;

  /// 先验地图点（世界系，3xN）。成功加载或构建地图后有效。
  const Eigen::Matrix3Xd & map_points() const;

  /// 把先验地图导出成 PCD（世界系），便于外部检查/复用。
  bool save_map(const std::string & path, std::string * error = nullptr) const;

  /// 按给定位姿把查询点变到地图系，计算内点率与截尾 RMSE。
  /// 可用于检验远距点的对齐。
  bool evaluate_pose(
    const Eigen::Matrix3Xd & query_points,
    const Eigen::Matrix4d & pose,
    double * fitness,
    double * rmse) const;

  /// 单帧精配准。
  /// @param query_points 查询帧原始点云（3 x N，雷达系）
  /// @param init         初值位姿 T_map<-lidar
  /// @param result       输出（同时带回 ok / fitness / rmse 等信息）
  bool relocalize(
    const Eigen::Matrix3Xd & query_points,
    const Eigen::Matrix4d & init,
    RelocResult * result,
    std::string * error);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace fast_robust_icp

#endif  // FAST_ROBUST_ICP_RELOCALIZATION_H
