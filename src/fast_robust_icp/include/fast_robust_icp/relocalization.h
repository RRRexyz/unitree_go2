// 回环结果 -> 精配准：把 loop_result.csv 里的粗位姿当初值，用 fast_robust_icp 的
// 鲁棒 ICP 逐帧精配准，输出精度更高的初始位姿（T_map<-lidar）。
//
// 这个文件只依赖 Eigen 与 registration.h，不含任何 ROS 代码，方便单独测试：
//   Relocalizer reloc(options);
//   reloc.build_map(map_pcd_dir, map_pose_file, &error);
//   reloc.relocalize(query_points, init_pose, &result, &error);
//
// 整体流程：
//   1) 先验地图：读 campus1/velodyne + pose.txt，按位姿变到 map 系后体素降采样，
//      建成一张全局点云并建 KD-tree（只做一次）；
//   2) 每帧：以初值为中心从全局地图里裁一小块局部子图，估法向作为目标；
//      把查询帧按初值变到 map 系、裁掉过远的点，作为源；
//   3) 用 RICP（点到面）精配准，然后用"对全局地图的最近邻距离"评估质量；
//   4) 质量不达标时，在初值附近做小范围多假设搜索兜底（默认 ±3 m / ±15°）。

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

/// 由 x y z（米）与 yaw（度，绕 map 系 z 轴）构造 4x4 位姿 T_map<-lidar。
/// 回环结果没有 roll/pitch，这里按"水平安装的雷达"处理。
Eigen::Matrix4d pose_from_xyz_yaw(double x, double y, double z, double yaw_deg);

/// 取 4x4 变换的 yaw（度）
double yaw_from_matrix(const Eigen::Matrix4d & transform);

/// btc_desc 回环检测输出的一行（loop_result.csv）
/// 列：query_id,cand_id,score,tx,ty,tz,yaw
struct LoopRecord
{
  int query_id = -1;
  int cand_id = -1;
  double score = 0.0;
  double tx = 0.0;
  double ty = 0.0;
  double tz = 0.0;
  double yaw_deg = 0.0;

  /// 回环给出的位姿（语义由调用方决定：绝对位姿，或"查询帧到候选帧"的相对位姿）
  Eigen::Matrix4d pose() const {return pose_from_xyz_yaw(tx, ty, tz, yaw_deg);}
};

/// 读 loop_result.csv（带表头；yaw 单位为度）。空行与 # 开头的注释行会被跳过。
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
  double fitness_seed = 0.0;          ///< 邻域细化（种子）结果的内点率，ICV 的起点
  double rmse_seed = 0.0;             ///< 邻域细化结果的截尾 RMSE
  std::string source = "init";        ///< 最终位姿来自哪一步：icp / seed / init
  double shift = 0.0;                 ///< 精配准相对初值的平移修正量（米）
  double shift_yaw_deg = 0.0;         ///< 精配准相对初值的航向修正量（度，带符号）
  int iterations = 0;
  double ms = 0.0;
  bool used_fallback = false;         ///< 是否是多假设兜底找到的解
  bool used_seed = false;             ///< 是否采用了邻域细化（种子）的结果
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
  /// 方法、迭代次数、鲁棒核等，直接复用 fast_robust_icp 的参数；
  /// 注意 use_init 会被本模块覆盖（初值由 CSV 提供，内部按 identity 起步）。
  RegistrationOptions registration;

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

  // ---- 修正量限幅（防止局部极小把位姿拉到重复结构上）----
  /// 允许的最大 xy 修正（米）。回环粗位姿本身只有米级精度，精配准只该做小修正；
  /// 超过这个量级说明 ICP 滑到别处了，直接保留初值。
  double max_shift_xy = 8.0;
  /// 允许的最大 z 修正（米）
  double max_shift_z = 4.0;
  /// 允许的最大航向修正（度）
  double max_shift_yaw_deg = 25.0;
  /// 修正后内点率反而明显变差时是否退回初值
  bool keep_init_if_worse = true;

  // ---- 精配准前的邻域细化（种子）----
  /// 是否在跑 ICP 前，先在初值邻域做一次小范围 4 自由度搜索，用内点率挑起点。
  /// 回环粗位姿的误差主要在 z（三角化对高度不敏感）和几度航向，
  /// 先纠到内点率高的地方再 ICP，能显著减少滑到重复结构的概率。
  bool refine_seed = true;
  /// 邻域搜索的 xy 幅度（米）与步长（米）
  double seed_xy = 1.5;
  double seed_xy_step = 0.5;
  /// 邻域搜索的 z 幅度（米）与步长（米）
  double seed_z = 1.5;
  double seed_z_step = 0.25;
  /// 邻域搜索的航向幅度（度）与步长（度）
  double seed_yaw_deg = 6.0;
  double seed_yaw_step = 2.0;
  /// 邻域打分时最多用多少个查询点（降采样，控制耗时）
  int seed_points = 1500;
  /// 种子内点率比初值高出这么多才采纳（避免无意义的抖动）
  double seed_min_gain = 0.01;

  // ---- ICP 相对种子的修正量限幅（精配准只做微调）----
  /// ICP 相对起点允许的最大 xy 修正（米）。超过说明又滑到别的结构上了。
  double max_refine_shift_xy = 1.0;
  /// ICP 相对起点允许的最大 z 修正（米）
  double max_refine_shift_z = 1.0;
  /// ICP 相对起点允许的最大航向修正（度）
  double max_refine_yaw_deg = 3.0;

  // ---- 多假设兜底 ----
  bool enable_fallback = true;
  /// xy 方向扰动幅度（米）
  double fallback_xy = 3.0;
  /// z 方向扰动幅度（米）
  double fallback_z = 2.0;
  /// yaw 扰动幅度（度）
  double fallback_yaw_deg = 15.0;
  /// 粗搜后保留几个假设做完整 ICP
  int fallback_keep = 2;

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

  bool map_ready() const;

  /// 全局地图点数（体素降采样之后）
  std::size_t map_point_count() const;

  /// 先验地图点（世界系，3xN）。调用 build_map() 之后有效。
  const Eigen::Matrix3Xd & map_points() const;

  /// 把先验地图导出成 PCD（世界系），便于外部检查/复用。
  bool save_map(const std::string & path, std::string * error = nullptr) const;

  /// 只评估一个位姿的质量（不做配准）：把 query_points 按 pose 变到 map 系，
  /// 统计落在先验地图 eval_inlier_dist 以内的点占比（fitness）与截尾 RMSE。
  /// 便于对比"初值 / 精配准结果 / 其它来源的位姿"。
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
