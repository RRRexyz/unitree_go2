#include "fast_robust_icp/relocalization.h"

#include <sys/stat.h>
#include <sys/types.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <unordered_map>
#include <utility>

#include "fast_robust_icp/kdtree_index.h"
#include "fast_robust_icp/normal_estimation.h"
#include "fast_robust_icp/pcd_io.h"

namespace fast_robust_icp
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

std::string trim(const std::string & text)
{
  const std::size_t first = text.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return std::string();
  }
  const std::size_t last = text.find_last_not_of(" \t\r\n");
  return text.substr(first, last - first + 1);
}

/// 按空白 / 逗号切分
std::vector<std::string> split_tokens(const std::string & line)
{
  std::vector<std::string> tokens;
  std::string current;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (c == ' ' || c == '\t' || c == ',' || c == '\r') {
      if (!current.empty()) {
        tokens.push_back(current);
        current.clear();
      }
    } else {
      current.push_back(c);
    }
  }
  if (!current.empty()) {
    tokens.push_back(current);
  }
  return tokens;
}

/// 把 "dir" + "/000123.pcd" 拼起来，正确处理 dir 结尾有无斜杠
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

/// 逐级创建目录（等价于 mkdir -p），已存在时返回 true
bool make_directories(const std::string & path)
{
  if (path.empty()) {
    return false;
  }
  std::string current;
  for (std::size_t i = 0; i < path.size(); ++i) {
    current.push_back(path[i]);
    if (path[i] == '/' || i + 1 == path.size()) {
      if (current == "/" || current.empty()) {
        continue;
      }
      if (mkdir(current.c_str(), 0755) != 0) {
        struct stat st;
        if (stat(current.c_str(), &st) != 0 || !S_ISDIR(st.st_mode)) {
          return false;
        }
      }
    }
  }
  return true;
}

/// 体素坐标打成一个 64bit 键（每轴 21 bit，偏移 2^20；0.3 m 体素下覆盖 ±300 km）
inline std::int64_t voxel_key(int ix, int iy, int iz)
{
  const std::int64_t offset = 1 << 20;
  const std::int64_t mask = (1 << 21) - 1;
  return ((static_cast<std::int64_t>(ix) + offset) & mask) |
         (((static_cast<std::int64_t>(iy) + offset) & mask) << 21) |
         (((static_cast<std::int64_t>(iz) + offset) & mask) << 42);
}

/// 体素累加器：用坐标和 + 计数求平均，避免第一个落进来的点主导结果
struct VoxelAccumulator
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  int count = 0;
};

}  // namespace

// ---------------------------------------------------------------------------
// 位姿小工具
// ---------------------------------------------------------------------------

Eigen::Matrix4d pose_from_xyz_yaw(double x, double y, double z, double yaw_deg)
{
  const double yaw = yaw_deg * kPi / 180.0;
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);

  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform(0, 0) = c;
  transform(0, 1) = -s;
  transform(1, 0) = s;
  transform(1, 1) = c;
  transform(0, 3) = x;
  transform(1, 3) = y;
  transform(2, 3) = z;
  return transform;
}

namespace {
/// 把角度折算到 [-180, 180]
double wrap_degrees(double angle)
{
  while (angle > 180.0) {
    angle -= 360.0;
  }
  while (angle < -180.0) {
    angle += 360.0;
  }
  return angle;
}
}  // namespace

double yaw_from_matrix(const Eigen::Matrix4d & transform)
{
  return std::atan2(transform(1, 0), transform(0, 0)) * 180.0 / kPi;
}

// ---------------------------------------------------------------------------
// CSV / pose.txt 读写
// ---------------------------------------------------------------------------

bool read_loop_csv(
  const std::string & path,
  std::vector<LoopRecord> * records,
  std::string * error)
{
  if (records == nullptr) {
    if (error != nullptr) {
      *error = "read_loop_csv: records 输出指针为空";
    }
    return false;
  }
  records->clear();

  std::ifstream stream(path);
  if (!stream.is_open()) {
    if (error != nullptr) {
      *error = "无法打开回环结果文件: " + path;
    }
    return false;
  }

  std::string line;
  int line_number = 0;
  while (std::getline(stream, line)) {
    ++line_number;
    const std::string text = trim(line);
    if (text.empty() || text[0] == '#') {
      continue;
    }

    const std::vector<std::string> tokens = split_tokens(text);
    if (tokens.size() < 7) {
      if (line_number == 1) {
        continue;  // 表头
      }
      if (error != nullptr) {
        std::ostringstream oss;
        oss << "回环结果第 " << line_number << " 行列数不足（需要 7 列）: " << text;
        *error = oss.str();
      }
      return false;
    }

    LoopRecord record;
    try {
      record.query_id = std::stoi(tokens[0]);
      record.cand_id = std::stoi(tokens[1]);
    } catch (const std::exception &) {
      if (line_number == 1) {
        continue;  // 表头（"query_id,cand_id,..."）
      }
      if (error != nullptr) {
        std::ostringstream oss;
        oss << "回环结果第 " << line_number << " 行的 id 不是整数: " << text;
        *error = oss.str();
      }
      return false;
    }

    try {
      record.score = std::stod(tokens[2]);
      record.tx = std::stod(tokens[3]);
      record.ty = std::stod(tokens[4]);
      record.tz = std::stod(tokens[5]);
      record.yaw_deg = std::stod(tokens[6]);
    } catch (const std::exception &) {
      if (error != nullptr) {
        std::ostringstream oss;
        oss << "回环结果第 " << line_number << " 行有无法解析的数值: " << text;
        *error = oss.str();
      }
      return false;
    }
    records->push_back(record);
  }

  if (records->empty() && error != nullptr) {
    *error = "回环结果文件里没有任何有效行: " + path;
  }
  return !records->empty();
}

bool read_pose_file(
  const std::string & path,
  std::vector<Eigen::Matrix4d> * poses,
  std::string * error)
{
  if (poses == nullptr) {
    if (error != nullptr) {
      *error = "read_pose_file: poses 输出指针为空";
    }
    return false;
  }
  poses->clear();

  std::ifstream stream(path);
  if (!stream.is_open()) {
    if (error != nullptr) {
      *error = "无法打开位姿文件: " + path;
    }
    return false;
  }

  std::string line;
  int line_number = 0;
  while (std::getline(stream, line)) {
    ++line_number;
    const std::string text = trim(line);
    if (text.empty() || text[0] == '#') {
      continue;
    }

    const std::vector<std::string> tokens = split_tokens(text);
    if (tokens.size() < 7) {
      if (error != nullptr) {
        std::ostringstream oss;
        oss << "位姿文件第 " << line_number << " 行列数不足（需要 x y z qx qy qz qw）";
        *error = oss.str();
      }
      return false;
    }

    // 本仓库的 pose.txt 是 "时间戳 x y z qx qy qz qw" 共 8 列：
    // 取最后 7 列，兼容 7 列（无时间戳）与 8 列两种写法。
    const std::size_t offset = tokens.size() - 7;
    double values[7] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    try {
      for (std::size_t i = 0; i < 7; ++i) {
        values[i] = std::stod(tokens[offset + i]);
      }
    } catch (const std::exception &) {
      if (error != nullptr) {
        std::ostringstream oss;
        oss << "位姿文件第 " << line_number << " 行有无法解析的数值: " << text;
        *error = oss.str();
      }
      return false;
    }

    Eigen::Quaterniond quaternion(values[6], values[3], values[4], values[5]);
    if (quaternion.norm() < 1e-9) {
      if (error != nullptr) {
        std::ostringstream oss;
        oss << "位姿文件第 " << line_number << " 行四元数模长为 0";
        *error = oss.str();
      }
      return false;
    }
    quaternion.normalize();

    Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
    pose.block<3, 3>(0, 0) = quaternion.toRotationMatrix();
    pose(0, 3) = values[0];
    pose(1, 3) = values[1];
    pose(2, 3) = values[2];
    poses->push_back(pose);
  }

  if (poses->empty() && error != nullptr) {
    *error = "位姿文件里没有任何有效行: " + path;
  }
  return !poses->empty();
}

bool write_transform_file(
  const std::string & path,
  const Eigen::Matrix4d & transform,
  std::string * error)
{
  const std::size_t slash = path.find_last_of('/');
  if (slash != std::string::npos && slash > 0) {
    if (!make_directories(path.substr(0, slash))) {
      if (error != nullptr) {
        *error = "无法创建输出目录: " + path.substr(0, slash);
      }
      return false;
    }
  }

  std::ofstream stream(path);
  if (!stream.is_open()) {
    if (error != nullptr) {
      *error = "无法写入变换文件: " + path;
    }
    return false;
  }
  stream << std::setprecision(12);
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      stream << transform(row, col) << (col + 1 == 4 ? '\n' : ' ');
    }
  }
  return true;
}

std::string reloc_csv_header()
{
  return "query_id,cand_id,score,ok,x,y,z,qx,qy,qz,qw,yaw_deg,fitness,rmse,iterations,ms,fallback,"
         "shift_m,shift_yaw_deg,fitness_init,rmse_init,fitness_solved,rmse_solved,"
         "fitness_seed,rmse_seed,seed,source\n";
}

std::string reloc_csv_row(const RelocResult & result)
{
  const Eigen::Matrix3d rotation = result.transform.block<3, 3>(0, 0);
  Eigen::Quaterniond quaternion(rotation);
  quaternion.normalize();
  // 统一成 w >= 0 的表示，避免同一姿态出现两个符号
  if (quaternion.w() < 0.0) {
    quaternion.coeffs() *= -1.0;
  }

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(6);
  oss << result.query_id << ','
      << result.cand_id << ','
      << std::setprecision(6) << result.score << ','
      << (result.ok ? 1 : 0) << ','
      << result.transform(0, 3) << ','
      << result.transform(1, 3) << ','
      << result.transform(2, 3) << ','
      << quaternion.x() << ','
      << quaternion.y() << ','
      << quaternion.z() << ','
      << quaternion.w() << ','
      << yaw_from_matrix(result.transform) << ','
      << result.fitness << ','
      << result.rmse << ','
      << result.iterations << ','
      << result.ms << ','
      << (result.used_fallback ? 1 : 0) << ','
      << result.shift << ','
      << result.shift_yaw_deg << ','
      << result.fitness_init << ','
      << result.rmse_init << ','
      << result.fitness_solved << ','
      << result.rmse_solved << ','
      << result.fitness_seed << ','
      << result.rmse_seed << ','
      << (result.used_seed ? 1 : 0) << ','
      << result.source;
  return oss.str();
}

// ---------------------------------------------------------------------------
// Relocalizer 实现
// ---------------------------------------------------------------------------

struct Relocalizer::Impl
{
  explicit Impl(const RelocOptions & opts)
  : options(opts) {}

  /// 先验地图 + 全局 KD-tree（只建一次）
  bool build_map(const std::string & pcd_dir, const std::string & pose_file, std::string * error);

  /// 从全局地图裁一块以 center 为中心、半径 radius、z 半高 z_half 的局部子图
  Eigen::Matrix3Xd crop_map(
    const Eigen::Vector3d & center, double radius, double z_half) const;

  /// 用全局地图评估一帧的对齐质量：内点率 + 截尾 RMSE
  void evaluate(const Eigen::Matrix3Xd & points, double * fitness, double * rmse) const;

  /// 在给定扰动下跑一次完整配准，返回精配准后的绝对位姿
  bool solve_once(
    const Eigen::Matrix3Xd & source_map,
    const Eigen::Matrix3Xd & target,
    const Eigen::Matrix3Xd & target_normals,
    const Eigen::Matrix4d & delta,
    const Eigen::Matrix4d & init,
    RelocResult * result,
    std::string * error);

  /// 初值邻域 4 自由度搜索：返回让内点率最高的扰动 delta（map 系，含平移与绕 z 旋转）
  Eigen::Matrix4d seed_search(
    const Eigen::Matrix3Xd & source_map,
    const Eigen::Matrix3Xd & target,
    const Eigen::Matrix4d & init,
    double * seed_fitness) const;

  /// 多假设兜底：粗搜一组扰动，取最好的几个跑完整 ICP
  bool fallback_search(
    const Eigen::Matrix3Xd & source_map,
    const Eigen::Matrix3Xd & target,
    const Eigen::Matrix3Xd & target_normals,
    const Eigen::Matrix4d & init,
    RelocResult * result);

  RelocOptions options;
  std::vector<Eigen::Matrix4d> map_poses;
  Eigen::Matrix3Xd map_points;
  std::unique_ptr<KdTreeIndex> map_index;
};

bool Relocalizer::Impl::build_map(
  const std::string & pcd_dir,
  const std::string & pose_file,
  std::string * error)
{
  if (!read_pose_file(pose_file, &map_poses, error)) {
    return false;
  }

  const double leaf = std::max(options.voxel_leaf, 1e-3);
  const double inverse_leaf = 1.0 / leaf;

  std::unordered_map<std::int64_t, VoxelAccumulator> voxels;
  voxels.reserve(1 << 20);

  const int total = static_cast<int>(map_poses.size());
  int used = 0;
  int missing = 0;

  for (int index = 0; index < total; ++index) {
    const std::string path = frame_path(pcd_dir, index);
    Eigen::Matrix3Xd points(3, 0);
    Eigen::Matrix3Xd normals(3, 0);
    Eigen::Matrix3Xd colors(3, 0);
    std::string read_error;
    if (!read_point_cloud(path, &points, &normals, &colors, &read_error)) {
      ++missing;
      continue;
    }
    if (points.cols() == 0) {
      ++missing;
      continue;
    }

    // 传感器系 -> map 系
    Eigen::Matrix3Xd world = map_poses[static_cast<std::size_t>(index)].block<3, 3>(0, 0) *
      points;
    world.colwise() += map_poses[static_cast<std::size_t>(index)].block<3, 1>(0, 3);

    for (int i = 0; i < world.cols(); ++i) {
      const double x = world(0, i);
      const double y = world(1, i);
      const double z = world(2, i);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      const std::int64_t key = voxel_key(
        static_cast<int>(std::floor(x * inverse_leaf)),
        static_cast<int>(std::floor(y * inverse_leaf)),
        static_cast<int>(std::floor(z * inverse_leaf)));
      VoxelAccumulator & accumulator = voxels[key];
      accumulator.x += x;
      accumulator.y += y;
      accumulator.z += z;
      accumulator.count += 1;
    }
    ++used;

    if (options.verbose && (index + 1) % 200 == 0) {
      std::cout << "  先验地图: " << (index + 1) << " / " << total
                << " 帧，体素 " << voxels.size() << std::endl;
    }
  }

  if (voxels.empty()) {
    if (error != nullptr) {
      *error = "先验地图为空：pcd_dir 里没有能读到的点云（" + pcd_dir + "）";
    }
    return false;
  }

  map_points.resize(3, static_cast<int>(voxels.size()));
  int column = 0;
  for (std::unordered_map<std::int64_t, VoxelAccumulator>::const_iterator it = voxels.begin();
    it != voxels.end(); ++it)
  {
    const VoxelAccumulator & accumulator = it->second;
    const double count = static_cast<double>(accumulator.count);
    map_points(0, column) = accumulator.x / count;
    map_points(1, column) = accumulator.y / count;
    map_points(2, column) = accumulator.z / count;
    ++column;
  }

  map_index.reset(new KdTreeIndex(map_points));

  if (options.verbose) {
    std::cout << "先验地图: " << used << " 帧（缺失 " << missing << " 帧），体素 "
              << leaf << " m，降采样后 " << map_points.cols() << " 点" << std::endl;
  }
  return true;
}

Eigen::Matrix3Xd Relocalizer::Impl::crop_map(
  const Eigen::Vector3d & center, double radius, double z_half) const
{
  Eigen::Matrix3Xd cropped(3, 0);
  if (!map_index) {
    return cropped;
  }

  std::vector<std::size_t> ids;
  map_index->radius(center, radius, &ids);
  if (ids.empty()) {
    return cropped;
  }

  Eigen::Matrix3Xd buffer(3, static_cast<int>(ids.size()));
  int count = 0;
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const std::size_t id = ids[i];
    if (std::fabs(map_points(2, static_cast<int>(id)) - center(2)) > z_half) {
      continue;
    }
    buffer(0, count) = map_points(0, static_cast<int>(id));
    buffer(1, count) = map_points(1, static_cast<int>(id));
    buffer(2, count) = map_points(2, static_cast<int>(id));
    ++count;
  }
  return buffer.leftCols(count);
}

void Relocalizer::Impl::evaluate(
  const Eigen::Matrix3Xd & points,
  double * fitness,
  double * rmse) const
{
  if (fitness == nullptr || rmse == nullptr) {
    return;
  }
  *fitness = 0.0;
  *rmse = std::numeric_limits<double>::infinity();

  const int count = static_cast<int>(points.cols());
  if (count == 0 || !map_index) {
    return;
  }

  std::vector<double> distances(static_cast<std::size_t>(count), 0.0);
#ifdef _OPENMP
  #pragma omp parallel for schedule(dynamic, 512)
#endif
  for (int i = 0; i < count; ++i) {
    double sq_distance = 0.0;
    map_index->nearest(points.col(i), &sq_distance);
    distances[static_cast<std::size_t>(i)] = std::sqrt(sq_distance);
  }

  int inliers = 0;
  for (int i = 0; i < count; ++i) {
    if (distances[static_cast<std::size_t>(i)] <= options.eval_inlier_dist) {
      ++inliers;
    }
  }
  *fitness = static_cast<double>(inliers) / static_cast<double>(count);

  // 截尾 RMSE：只用距离最小的那部分点，避免地图没覆盖到的点把指标拖坏
  int keep = static_cast<int>(std::floor(options.eval_trim_ratio * count));
  keep = std::max(1, std::min(keep, count));
  std::vector<double> trimmed = distances;
  std::nth_element(trimmed.begin(), trimmed.begin() + (keep - 1), trimmed.end());
  trimmed.resize(static_cast<std::size_t>(keep));

  double sum = 0.0;
  for (int i = 0; i < keep; ++i) {
    sum += trimmed[static_cast<std::size_t>(i)] * trimmed[static_cast<std::size_t>(i)];
  }
  *rmse = std::sqrt(sum / static_cast<double>(keep));
}

namespace {
/// 把点云按 4x4 变换搬到 map 系
Eigen::Matrix3Xd transform_points(const Eigen::Matrix3Xd & points, const Eigen::Matrix4d & transform)
{
  Eigen::Matrix3Xd moved = transform.block<3, 3>(0, 0) * points;
  moved.colwise() += transform.block<3, 1>(0, 3);
  return moved;
}
}  // namespace

Eigen::Matrix4d Relocalizer::Impl::seed_search(
  const Eigen::Matrix3Xd & source_map,
  const Eigen::Matrix3Xd & target,
  const Eigen::Matrix4d & init,
  double * seed_fitness) const
{
  // 邻域搜索的候选都在初值 ±2 m 内，用局部子图建一棵小树打分，
  // 比反复查询上百万点的全局地图树快一个数量级。
  KdTreeIndex local_index(target);
  const double inlier_squared = options.eval_inlier_dist * options.eval_inlier_dist;

  // 查询点降采样：邻域搜索只要相对高低，不需要全分辨率
  const int stride = std::max(
    1, static_cast<int>(std::ceil(
      static_cast<double>(source_map.cols()) / std::max(options.seed_points, 100))));
  const int sample_count = (source_map.cols() + stride - 1) / stride;
  Eigen::Matrix3Xd sample(3, sample_count);
  for (int i = 0; i < sample_count; ++i) {
    sample.col(i) = source_map.col(i * stride);
  }

  const Eigen::Vector3d pivot = init.block<3, 1>(0, 3);
  Eigen::Matrix4d best_delta = Eigen::Matrix4d::Identity();
  double best_fitness = 0.0;
  if (seed_fitness != nullptr) {
    *seed_fitness = 0.0;
  }

  const int xy_steps = static_cast<int>(options.seed_xy / options.seed_xy_step + 1e-6);
  const int z_steps = static_cast<int>(options.seed_z / options.seed_z_step + 1e-6);
  const int yaw_steps = static_cast<int>(options.seed_yaw_deg / options.seed_yaw_step + 1e-6);

  for (int ix = -xy_steps; ix <= xy_steps; ++ix) {
    for (int iy = -xy_steps; iy <= xy_steps; ++iy) {
      for (int iz = -z_steps; iz <= z_steps; ++iz) {
        for (int iyaw = -yaw_steps; iyaw <= yaw_steps; ++iyaw) {
          // delta = 平移(dx,dy,dz) * 绕传感器位置转(dyaw)
          const Eigen::AngleAxisd rotation(
            Eigen::AngleAxisd(iyaw * options.seed_yaw_step * M_PI / 180.0,
            Eigen::Vector3d::UnitZ()));
          const Eigen::Vector3d translation(
            ix * options.seed_xy_step, iy * options.seed_xy_step,
            iz * options.seed_z_step);

          Eigen::Matrix3Xd moved = rotation.toRotationMatrix() * (sample.colwise() - pivot);
          moved.colwise() += pivot + translation;

          int inliers = 0;
          for (int i = 0; i < moved.cols(); ++i) {
            double squared = 0.0;
            local_index.nearest(moved.col(i), &squared);
            if (squared <= inlier_squared) {
              ++inliers;
            }
          }
          const double fitness = moved.cols() > 0 ?
            static_cast<double>(inliers) / static_cast<double>(moved.cols()) : 0.0;
          if (fitness > best_fitness) {
            best_fitness = fitness;
            best_delta = Eigen::Matrix4d::Identity();
            best_delta.block<3, 3>(0, 0) = rotation.toRotationMatrix();
            best_delta.block<3, 1>(0, 3) =
              pivot + translation - rotation.toRotationMatrix() * pivot;
          }
        }
      }
    }
  }

  if (seed_fitness != nullptr) {
    *seed_fitness = best_fitness;
  }
  return best_delta;
}

bool Relocalizer::Impl::solve_once(
  const Eigen::Matrix3Xd & source_map,
  const Eigen::Matrix3Xd & target,
  const Eigen::Matrix3Xd & target_normals,
  const Eigen::Matrix4d & delta,
  const Eigen::Matrix4d & init,
  RelocResult * result,
  std::string * error)
{
  // 源点云按扰动 delta 再挪一下（delta 为单位阵时就是原样）
  Eigen::Matrix3Xd source = delta.block<3, 3>(0, 0) * source_map;
  source.colwise() += delta.block<3, 1>(0, 3);

  RegistrationOptions registration_options = options.registration;
  registration_options.use_init = false;
  registration_options.init_trans = Eigen::Matrix4d::Identity();
  registration_options.print_energy = false;

  const Eigen::Matrix3Xd empty(3, 0);
  const RegistrationResult registration = register_clouds(
    source, empty, empty, target, target_normals, registration_options);
  if (!registration.success) {
    if (error != nullptr) {
      *error = registration.message;
    }
    return false;
  }

  result->transform = registration.transform * delta * init;
  result->iterations = registration.iterations;
  evaluate(registration.registered, &result->fitness, &result->rmse);
  return true;
}

bool Relocalizer::Impl::fallback_search(
  const Eigen::Matrix3Xd & source_map,
  const Eigen::Matrix3Xd & target,
  const Eigen::Matrix3Xd & target_normals,
  const Eigen::Matrix4d & init,
  RelocResult * result)
{
  const double step_xy = std::max(options.fallback_xy, 0.0);
  const double step_z = std::max(options.fallback_z, 0.0);
  const double step_yaw = std::max(options.fallback_yaw_deg, 0.0);
  if (step_xy <= 0.0 && step_z <= 0.0 && step_yaw <= 0.0) {
    return false;
  }

  // 粗搜用的稀疏采样：最多 1200 个点就够分辨哪个假设更好
  const int total = static_cast<int>(source_map.cols());
  const int stride = std::max(1, total / 1200);
  Eigen::Matrix3Xd sample(3, 0);
  {
    int count = 0;
    sample.resize(3, (total + stride - 1) / stride);
    for (int i = 0; i < total; i += stride) {
      sample.col(count++) = source_map.col(i);
    }
    sample.conservativeResize(3, count);
  }

  struct Hypothesis
  {
    double dx;
    double dy;
    double dz;
    double dyaw;
    double score;
  };

  const double offsets[3] = {-1.0, 0.0, 1.0};
  std::vector<Hypothesis> hypotheses;
  hypotheses.reserve(81);
  for (int ix = 0; ix < 3; ++ix) {
    for (int iy = 0; iy < 3; ++iy) {
      for (int iz = 0; iz < 3; ++iz) {
        for (int iyaw = 0; iyaw < 3; ++iyaw) {
          Hypothesis hypothesis;
          hypothesis.dx = offsets[ix] * step_xy;
          hypothesis.dy = offsets[iy] * step_xy;
          hypothesis.dz = offsets[iz] * step_z;
          hypothesis.dyaw = offsets[iyaw] * step_yaw;
          hypothesis.score = 0.0;
          hypotheses.push_back(hypothesis);
        }
      }
    }
  }

  // 粗打分：把采样点按假设挪过去，看落在先验地图 eval_inlier_dist 内的比例
  const int sample_count = static_cast<int>(sample.cols());
  std::vector<double> distances(static_cast<std::size_t>(sample_count), 0.0);
  for (std::size_t h = 0; h < hypotheses.size(); ++h) {
    const Eigen::Matrix4d delta = pose_from_xyz_yaw(
      hypotheses[h].dx, hypotheses[h].dy, hypotheses[h].dz, hypotheses[h].dyaw);
    const Eigen::Matrix3d rotation = delta.block<3, 3>(0, 0);
    const Eigen::Vector3d translation = delta.block<3, 1>(0, 3);

    int inliers = 0;
    for (int i = 0; i < sample_count; ++i) {
      const Eigen::Vector3d point = rotation * sample.col(i) + translation;
      double sq_distance = 0.0;
      map_index->nearest(point, &sq_distance);
      if (std::sqrt(sq_distance) <= options.eval_inlier_dist) {
        ++inliers;
      }
    }
    hypotheses[h].score = sample_count > 0 ?
      static_cast<double>(inliers) / static_cast<double>(sample_count) : 0.0;
  }

  std::vector<std::size_t> order(hypotheses.size());
  for (std::size_t i = 0; i < order.size(); ++i) {
    order[i] = i;
  }
  std::stable_sort(
    order.begin(), order.end(),
    [&hypotheses](std::size_t a, std::size_t b) {
      return hypotheses[a].score > hypotheses[b].score;
    });

  // 挑峰：彼此至少差一格，避免选到同一个盆地的相邻假设
  std::vector<std::size_t> picked;
  const int keep = std::max(1, options.fallback_keep);
  for (std::size_t i = 0; i < order.size() && static_cast<int>(picked.size()) < keep; ++i) {
    const Hypothesis & candidate = hypotheses[order[i]];
    bool too_close = false;
    for (std::size_t j = 0; j < picked.size(); ++j) {
      const Hypothesis & chosen = hypotheses[picked[j]];
      if (std::fabs(candidate.dx - chosen.dx) < step_xy * 0.5 &&
        std::fabs(candidate.dy - chosen.dy) < step_xy * 0.5 &&
        std::fabs(candidate.dz - chosen.dz) < step_z * 0.5 &&
        std::fabs(candidate.dyaw - chosen.dyaw) < step_yaw * 0.5)
      {
        too_close = true;
        break;
      }
    }
    if (!too_close) {
      picked.push_back(order[i]);
    }
  }

  bool improved = false;
  RelocResult best;
  bool has_best = false;
  std::string last_error;

  for (std::size_t i = 0; i < picked.size(); ++i) {
    const Hypothesis & hypothesis = hypotheses[picked[i]];
    const Eigen::Matrix4d delta = pose_from_xyz_yaw(
      hypothesis.dx, hypothesis.dy, hypothesis.dz, hypothesis.dyaw);

    RelocResult attempt;
    attempt.query_id = result->query_id;
    attempt.cand_id = result->cand_id;
    attempt.score = result->score;
    attempt.init = init;
    std::string solve_error;
    if (!solve_once(source_map, target, target_normals, delta, init, &attempt, &solve_error)) {
      last_error = solve_error;
      continue;
    }
    attempt.used_fallback = true;

    if (!has_best || attempt.fitness > best.fitness ||
      (attempt.fitness == best.fitness && attempt.rmse < best.rmse))
    {
      best = attempt;
      has_best = true;
    }
  }

  if (!has_best) {
    result->note = last_error;
    return false;
  }

  improved = best.fitness > result->fitness;
  if (improved) {
    *result = best;
  }
  return improved;
}

Relocalizer::Relocalizer(const RelocOptions & options)
: impl_(new Impl(options))
{
}

Relocalizer::~Relocalizer() = default;

bool Relocalizer::build_map(
  const std::string & pcd_dir,
  const std::string & pose_file,
  std::string * error)
{
  return impl_->build_map(pcd_dir, pose_file, error);
}

bool Relocalizer::map_ready() const
{
  return impl_->map_index != nullptr;
}

const Eigen::Matrix3Xd & Relocalizer::map_points() const
{
  static const Eigen::Matrix3Xd empty(3, 0);
  return impl_->map_points.cols() > 0 ? impl_->map_points : empty;
}

bool Relocalizer::save_map(const std::string & path, std::string * error) const
{
  if (impl_->map_points.cols() == 0) {
    if (error != nullptr) {
      *error = "先验地图还是空的，先调用 build_map()";
    }
    return false;
  }
  return write_pcd_file(path, impl_->map_points, Eigen::Matrix3Xd(3, 0),
           Eigen::Matrix3Xd(3, 0), error);
}

std::size_t Relocalizer::map_point_count() const
{
  return static_cast<std::size_t>(impl_->map_points.cols());
}

bool Relocalizer::evaluate_pose(
  const Eigen::Matrix3Xd & query_points,
  const Eigen::Matrix4d & pose,
  double * fitness,
  double * rmse) const
{
  if (fitness == nullptr || rmse == nullptr) {
    return false;
  }
  if (!impl_->map_index) {
    return false;
  }
  if (query_points.cols() == 0) {
    *fitness = 0.0;
    *rmse = std::numeric_limits<double>::infinity();
    return true;
  }

  Eigen::Matrix3Xd points = pose.block<3, 3>(0, 0) * query_points;
  points.colwise() += pose.block<3, 1>(0, 3);
  impl_->evaluate(points, fitness, rmse);
  return true;
}

bool Relocalizer::relocalize(
  const Eigen::Matrix3Xd & query_points,
  const Eigen::Matrix4d & init,
  RelocResult * result,
  std::string * error)
{
  if (result == nullptr) {
    if (error != nullptr) {
      *error = "relocalize: result 输出指针为空";
    }
    return false;
  }
  // 调用方会在 result 里预放 query_id / cand_id / score（用于回填输出），
  // 这里先取出来，再清空结构体，最后写回去。
  const int query_id = result->query_id;
  const int cand_id = result->cand_id;
  const double score = result->score;
  *result = RelocResult();
  result->query_id = query_id;
  result->cand_id = cand_id;
  result->score = score;
  result->init = init;

  const auto begin = std::chrono::steady_clock::now();
  auto lap = begin;
  auto take_lap = [&]() {
    const auto now = std::chrono::steady_clock::now();
    const double ms = std::chrono::duration<double>(now - lap).count() * 1000.0;
    lap = now;
    return ms;
  };

  if (query_points.cols() < 100) {
    if (error != nullptr) {
      *error = "查询帧点数太少（< 100）";
    }
    return false;
  }
  if (!impl_->map_index) {
    if (error != nullptr) {
      *error = "先验地图还没构建，先调用 build_map()";
    }
    return false;
  }
  if (!init.allFinite() || !(init.block<3, 3>(0, 0).determinant() > 1e-6)) {
    if (error != nullptr) {
      *error = "初值位姿无效（含 NaN 或旋转部分不可逆）";
    }
    return false;
  }

  const Eigen::Vector3d center = init.block<3, 1>(0, 3);

  // ---- 1) 目标：以初值为中心的局部子图（带上兜底扰动的余量）+ 法向 ----
  const double crop_radius = impl_->options.submap_radius +
    (impl_->options.enable_fallback ? std::max(impl_->options.fallback_xy, 0.0) : 0.0) + 1.0;
  const double crop_z_half = impl_->options.submap_z_half +
    (impl_->options.enable_fallback ? std::max(impl_->options.fallback_z, 0.0) : 0.0);

  const Eigen::Matrix3Xd target = impl_->crop_map(center, crop_radius, crop_z_half);
  if (target.cols() < 200) {
    if (error != nullptr) {
      std::ostringstream oss;
      oss << "初值附近先验地图点太少（" << target.cols() << " 点），可能初值离地图太远";
      *error = oss.str();
    }
    return false;
  }

  if (impl_->options.verbose) {
    std::cout << "[计时] 裁子图 " << take_lap() << " ms（" << target.cols() << " 点）" << std::endl;
  } else {
    take_lap();
  }

  Eigen::Matrix3Xd target_normals;
  std::string normal_error;
  if (!estimate_normals(target, impl_->options.normal_k, &target_normals, &normal_error)) {
    if (error != nullptr) {
      *error = normal_error;
    }
    return false;
  }

  if (impl_->options.verbose) {
    std::cout << "[计时] 估法向 " << take_lap() << " ms（k=" << impl_->options.normal_k << "）" << std::endl;
  } else {
    take_lap();
  }

  // ---- 2) 源：查询帧按初值变到 map 系，并裁掉过远的点 ----
  Eigen::Matrix3Xd source_map = init.block<3, 3>(0, 0) * query_points;
  source_map.colwise() += init.block<3, 1>(0, 3);

  {
    Eigen::Matrix3Xd buffer(3, source_map.cols());
    int count = 0;
    const double radius_squared =
      impl_->options.source_radius * impl_->options.source_radius;
    for (int i = 0; i < source_map.cols(); ++i) {
      const Eigen::Vector3d point = source_map.col(i);
      if (!point.allFinite()) {
        continue;
      }
      if ((point - center).squaredNorm() > radius_squared) {
        continue;
      }
      buffer.col(count++) = point;
    }
    source_map = buffer.leftCols(count);
  }
  if (source_map.cols() < 100) {
    if (error != nullptr) {
      *error = "初值附近的查询帧点太少，无法配准";
    }
    return false;
  }

  // ---- 3) 初值本身的对齐质量：作为"精配准到底有没有变好"的基准 ----
  double init_fitness = 0.0;
  double init_rmse = 0.0;
  impl_->evaluate(source_map, &init_fitness, &init_rmse);
  if (impl_->options.verbose) {
    std::cout << "[计时] 裁源 + 初值打分 " << take_lap() << " ms（源 " << source_map.cols() << " 点）"
              << std::endl;
  } else {
    take_lap();
  }

  // ---- 3.5) 初值邻域细化：先用小范围 4 自由度搜索把起点纠到内点率高的位置 ----
  //      回环粗位姿的误差主要在 z 与几度航向，直接 ICP 很容易滑到重复结构；
  //      先做这一步相当于给 ICP 一个"局部最优的起点"，后面只做微调。
  Eigen::Matrix4d seed_delta = Eigen::Matrix4d::Identity();
  double seed_fitness = init_fitness;
  bool used_seed = false;
  if (impl_->options.refine_seed) {
    const Eigen::Matrix4d candidate =
      impl_->seed_search(source_map, target, init, &seed_fitness);
    if (seed_fitness > init_fitness + impl_->options.seed_min_gain) {
      seed_delta = candidate;
      used_seed = true;
    } else {
      seed_fitness = init_fitness;
    }
  }

  // ---- 4) 从（细化后的）初值精配准 ----
  RelocResult current;
  current.query_id = result->query_id;
  current.cand_id = result->cand_id;
  current.score = result->score;
  current.init = init;

  if (impl_->options.verbose) {
    std::cout << "[计时] 邻域细化（种子）" << take_lap() << " ms（seed fitness "
              << seed_fitness << "）" << std::endl;
  } else {
    take_lap();
  }

  std::string solve_error;
  const bool solved = impl_->solve_once(
    source_map, target, target_normals, seed_delta, init, &current, &solve_error);
  if (impl_->options.verbose) {
    std::cout << "[计时] ICP " << take_lap() << " ms" << std::endl;
  } else {
    take_lap();
  }

  current.query_id = result->query_id;
  current.cand_id = result->cand_id;
  current.score = result->score;
  current.init = init;

  // ICP 自己给出的解的打分，先留一份：下面可能退回种子/初值，别把它覆盖掉
  const double solved_fitness = current.fitness;
  const double solved_rmse = current.rmse;

  if (!solved) {
    if (error != nullptr) {
      *error = solve_error;
    }
    const auto end = std::chrono::steady_clock::now();
    result->ms = std::chrono::duration<double>(end - begin).count() * 1000.0;
    return false;
  }

  // ---- 4.5) ICP 只该在种子上做微调：相对起点的修正量超限或没变好，就直接用种子结果 ----
  const Eigen::Matrix4d seed_pose = seed_delta * init;
  double seed_fit = 0.0;
  double seed_rmse = 0.0;
  impl_->evaluate(transform_points(source_map, seed_delta), &seed_fit, &seed_rmse);

  const Eigen::Vector3d refine_vec =
    current.transform.block<3, 1>(0, 3) - seed_pose.block<3, 1>(0, 3);
  const double refine_xy = std::hypot(refine_vec.x(), refine_vec.y());
  const double refine_z = std::fabs(refine_vec.z());
  const double refine_yaw = wrap_degrees(
    yaw_from_matrix(current.transform) - yaw_from_matrix(seed_pose));

  const bool refine_over_limit =
    refine_xy > impl_->options.max_refine_shift_xy ||
    refine_z > impl_->options.max_refine_shift_z ||
    std::fabs(refine_yaw) > impl_->options.max_refine_yaw_deg;

  current.fitness_solved = solved_fitness;
  current.rmse_solved = solved_rmse;
  current.fitness_seed = seed_fit;
  current.rmse_seed = seed_rmse;
  current.source = "icp";

  if (refine_over_limit || current.fitness < seed_fit - 0.01) {
    current.transform = seed_pose;
    current.fitness = seed_fit;
    current.rmse = seed_rmse;
    current.source = "seed";
    if (refine_over_limit) {
      std::ostringstream oss;
      oss << "ICP 修正量超限（xy " << refine_xy << " m / z " << refine_z << " m / yaw "
          << refine_yaw << " deg），保留" << (used_seed ? "邻域细化结果" : "CSV 初值");
      current.note = oss.str();
    } else {
      std::ostringstream oss;
      oss << "ICP 内点率反而变差（" << current.fitness << " < " << seed_fit << "），保留"
          << (used_seed ? "邻域细化结果" : "CSV 初值");
      current.note = oss.str();
    }
  }

  if (impl_->options.enable_fallback &&
    (current.fitness < impl_->options.accept_fitness ||
    current.rmse > impl_->options.accept_rmse))
  {
    // ---- 5) 质量不达标：局部多假设兜底 ----
    impl_->fallback_search(source_map, target, target_normals, init, &current);
  }

  // ---- 6) 修正量限幅：ICP 在重复结构（长直街道、同型楼房）上很容易滑到几十米外，
  //         明明局部残差更小、其实已经配错地方。回环粗位姿只有米级精度，
  //         精配准本来就只该做小修正，所以这里对修正量设上限，超限就退回初值。
  const Eigen::Vector3d shift_vec = current.transform.block<3, 1>(0, 3) - init.block<3, 1>(0, 3);
  const double shift_xy = std::hypot(shift_vec.x(), shift_vec.y());
  const double shift_z = std::fabs(shift_vec.z());
  const double shift_yaw = wrap_degrees(
    yaw_from_matrix(current.transform) - yaw_from_matrix(init));

  const auto revert_to_init = [&](const std::string & reason) {
    current.transform = init;
    current.fitness = init_fitness;
    current.rmse = init_rmse;
    current.used_fallback = false;
    current.source = "init";
    current.note = reason;
  };

  if (shift_xy > impl_->options.max_shift_xy ||
    shift_z > impl_->options.max_shift_z ||
    std::fabs(shift_yaw) > impl_->options.max_shift_yaw_deg)
  {
    std::ostringstream oss;
    oss << "修正量超限（xy " << shift_xy << " m / z " << shift_z << " m / yaw "
        << shift_yaw << " deg），保留 CSV 初值";
    revert_to_init(oss.str());
  } else if (impl_->options.keep_init_if_worse && current.fitness < init_fitness - 0.02) {
    std::ostringstream oss;
    oss << "精配准内点率反而变差（" << current.fitness << " < " << init_fitness << "），保留 CSV 初值";
    revert_to_init(oss.str());
  }

  current.fitness_init = init_fitness;
  current.rmse_init = init_rmse;
  current.used_seed = used_seed;
  current.shift = std::sqrt(shift_xy * shift_xy + shift_z * shift_z);
  current.shift_yaw_deg = shift_yaw;
  current.ok = current.fitness >= impl_->options.accept_fitness &&
    current.rmse <= impl_->options.accept_rmse;

  const auto end = std::chrono::steady_clock::now();
  current.ms = std::chrono::duration<double>(end - begin).count() * 1000.0;

  *result = current;
  return true;
}

}  // namespace fast_robust_icp
