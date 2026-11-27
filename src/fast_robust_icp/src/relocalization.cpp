#include "fast_robust_icp/relocalization.h"

#include <sys/stat.h>
#include <sys/types.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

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

std::vector<std::string> split_loop_columns(const std::string & line)
{
  // 保留 CSV 的空列，防止四元数分量错位。
  const std::size_t first_comma = line.find(',');
  if (first_comma == std::string::npos) {
    return split_tokens(line);
  }

  std::vector<std::string> columns;
  std::size_t start = 0;
  for (std::size_t end = first_comma; end != std::string::npos; end = line.find(',', start)) {
    columns.push_back(trim(line.substr(start, end - start)));
    start = end + 1;
  }
  columns.push_back(trim(line.substr(start)));
  return columns;
}

int parse_loop_id(const std::string & field)
{
  std::size_t end;
  const int value = std::stoi(field, &end);
  if (end != field.size()) {
    throw std::invalid_argument("invalid frame ID");
  }
  return value;
}

double parse_loop_value(const std::string & field)
{
  std::size_t end;
  const double value = std::stod(field, &end);
  if (end != field.size() || !std::isfinite(value)) {
    throw std::invalid_argument("invalid numeric field");
  }
  return value;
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

using MapVoxels = std::unordered_map<std::int64_t, VoxelAccumulator>;

void accumulate_voxels(
  const Eigen::Matrix3Xd & world, double inverse_leaf, MapVoxels & voxels)
{
  for (Eigen::Index i = 0; i < world.cols(); ++i) {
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
}

}  // namespace

// ---------------------------------------------------------------------------
// 位姿小工具
// ---------------------------------------------------------------------------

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

Eigen::Matrix4d LoopRecord::pose() const
{
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) = Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
  transform.block<3, 1>(0, 3) = Eigen::Vector3d(tx, ty, tz);
  return transform;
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

  const std::vector<std::string> column_names{
    "query_id", "cand_id", "score", "tx", "ty", "tz", "yaw", "qx", "qy", "qz", "qw"};
  bool header_read = false;
  int line_number = 0;
  const auto reject_line = [&](const char * reason) {
    records->clear();
    if (error != nullptr) {
      *error = "回环结果第 " + std::to_string(line_number) + " 行" + reason;
    }
    return false;
  };

  std::string line;
  while (std::getline(stream, line)) {
    ++line_number;
    if (line_number == 1 && line.compare(0, 3, "\xef\xbb\xbf") == 0) {
      line.erase(0, 3);
    }
    const std::string text = trim(line);
    if (text.empty() || text[0] == '#') {
      continue;
    }

    std::vector<std::string> columns = split_loop_columns(text);
    if (columns.size() != column_names.size()) {
      return reject_line("列数应为 11，必须包含四元数 qx,qy,qz,qw。请用 btc_desc_query 重新导出");
    }
    if (!header_read && records->empty() && columns.front() == "query_id") {
      if (columns[6] == "yaw_deg") {
        columns[6] = "yaw";
      }
      if (columns != column_names) {
        return reject_line("表头列名或顺序错误，旋转列应为 yaw,qx,qy,qz,qw");
      }
      header_read = true;
      continue;
    }

    LoopRecord record;
    try {
      record.query_id = parse_loop_id(columns[0]);
      record.cand_id = parse_loop_id(columns[1]);
      record.score = parse_loop_value(columns[2]);
      record.tx = parse_loop_value(columns[3]);
      record.ty = parse_loop_value(columns[4]);
      record.tz = parse_loop_value(columns[5]);
      parse_loop_value(columns[6]);  // yaw 仅供诊断。
      record.qx = parse_loop_value(columns[7]);
      record.qy = parse_loop_value(columns[8]);
      record.qz = parse_loop_value(columns[9]);
      record.qw = parse_loop_value(columns[10]);
      const double norm = Eigen::Quaterniond(record.qw, record.qx, record.qy, record.qz).norm();
      if (!std::isfinite(norm) || norm < 1e-9) {
        return reject_line("四元数模长无效");
      }
    } catch (const std::exception &) {
      return reject_line("含无效帧号、空列或非有限数值");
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
  return "query_id,cand_id,score,ok,x,y,z,qx,qy,qz,qw,yaw_deg,fitness,rmse,iterations,ms,"
         "shift_m,shift_yaw_deg,fitness_init,rmse_init,fitness_solved,rmse_solved,source\n";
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
      << result.shift << ','
      << result.shift_yaw_deg << ','
      << result.fitness_init << ','
      << result.rmse_init << ','
      << result.fitness_solved << ','
      << result.rmse_solved << ','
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
  bool load_map(const std::string & pcd_file, std::string * error);
  void index_map_voxels(const MapVoxels & voxels);

  /// 从全局地图裁一块以 center 为中心、半径 radius、z 半高 z_half 的局部子图
  Eigen::Matrix3Xd crop_map(
    const Eigen::Vector3d & center, double radius, double z_half) const;

  /// 用全局地图评估一帧的对齐质量：内点率 + 截尾 RMSE
  void evaluate(const Eigen::Matrix3Xd & points, double * fitness, double * rmse) const;

  RelocOptions options;
  Eigen::Matrix3Xd map_points;
  std::unique_ptr<KdTreeIndex> map_index;
};

bool Relocalizer::Impl::build_map(
  const std::string & pcd_dir,
  const std::string & pose_file,
  std::string * error)
{
  std::vector<Eigen::Matrix4d> map_poses;
  if (!read_pose_file(pose_file, &map_poses, error)) {
    return false;
  }

  const double leaf = std::max(options.voxel_leaf, 1e-3);
  const double inverse_leaf = 1.0 / leaf;

  MapVoxels voxels;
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
    const Eigen::Matrix4d & pose = map_poses[static_cast<std::size_t>(index)];
    Eigen::Matrix3Xd world = pose.block<3, 3>(0, 0) * points;
    world.colwise() += pose.block<3, 1>(0, 3);
    accumulate_voxels(world, inverse_leaf, voxels);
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

  index_map_voxels(voxels);

  if (options.verbose) {
    std::cout << "先验地图: " << used << " 帧（缺失 " << missing << " 帧），体素 "
              << leaf << " m，降采样后 " << map_points.cols() << " 点" << std::endl;
  }
  return true;
}

bool Relocalizer::Impl::load_map(const std::string & pcd_file, std::string * error)
{
  MapVoxels voxels;
  {
    Eigen::Matrix3Xd world;
    if (!read_pcd_file(pcd_file, &world, nullptr, nullptr, error)) {
      return false;
    }

    const double leaf = std::max(options.voxel_leaf, 1e-3);
    voxels.reserve(1 << 20);
    accumulate_voxels(world, 1.0 / leaf, voxels);
  }

  index_map_voxels(voxels);
  return true;
}

void Relocalizer::Impl::index_map_voxels(const MapVoxels & voxels)
{
  map_index.reset();
  map_points.resize(3, static_cast<Eigen::Index>(voxels.size()));
  Eigen::Index column = 0;
  for (const auto & voxel : voxels) {
    const VoxelAccumulator & accumulator = voxel.second;
    const double count = static_cast<double>(accumulator.count);
    map_points(0, column) = accumulator.x / count;
    map_points(1, column) = accumulator.y / count;
    map_points(2, column) = accumulator.z / count;
    ++column;
  }
  map_index.reset(new KdTreeIndex(map_points));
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

bool Relocalizer::load_map(const std::string & pcd_file, std::string * error)
{
  return impl_->load_map(pcd_file, error);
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
      *error = "先验地图还是空的，先调用 build_map() 或 load_map()";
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

  impl_->evaluate(transform_points(query_points, pose), fitness, rmse);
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

  const RelocOptions & options = impl_->options;
  if (options.registration.method != Method::PPL && options.registration.method != Method::RPPL) {
    if (error != nullptr) {
      *error = "精配准仅支持普通点到面 ICP（4）和鲁棒点到面 ICP（5）";
    }
    return false;
  }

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
      *error = "先验地图未就绪，先调用 build_map() 或 load_map()";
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

  // ---- 1) 目标：以初值为中心的局部子图 + 法向 ----
  const Eigen::Matrix3Xd target =
    impl_->crop_map(center, options.submap_radius + 1.0, options.submap_z_half);
  if (target.cols() < 200) {
    if (error != nullptr) {
      std::ostringstream oss;
      oss << "初值附近先验地图点太少（" << target.cols() << " 点），可能初值离地图太远";
      *error = oss.str();
    }
    return false;
  }

  if (options.verbose) {
    std::cout << "[计时] 裁子图 " << take_lap() << " ms（" << target.cols() << " 点）" << std::endl;
  }

  Eigen::Matrix3Xd target_normals;
  std::string normal_error;
  if (!estimate_normals(target, options.normal_k, &target_normals, &normal_error)) {
    if (error != nullptr) {
      *error = normal_error;
    }
    return false;
  }

  if (options.verbose) {
    std::cout << "[计时] 估法向 " << take_lap() << " ms（k=" << options.normal_k << "）" << std::endl;
  }

  // ---- 2) 源：查询帧按初值变到 map 系，并裁掉过远的点 ----
  Eigen::Matrix3Xd source_map = transform_points(query_points, init);

  {
    Eigen::Matrix3Xd buffer(3, source_map.cols());
    int count = 0;
    const double radius_squared = options.source_radius * options.source_radius;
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

  // ---- 3) 评估 BTC 初值，再从该位姿直接配准 ----
  impl_->evaluate(source_map, &result->fitness_init, &result->rmse_init);
  if (options.verbose) {
    std::cout << "[计时] 裁源 + 初值打分 " << take_lap() << " ms（源 " << source_map.cols() << " 点）"
              << std::endl;
  }

  RegistrationOptions registration_options = options.registration;
  // 源点已应用 BTC 初值，配准从单位增量开始。
  registration_options.center_align = false;
  registration_options.use_init = false;
  registration_options.print_energy = false;

  const Eigen::Matrix3Xd empty(3, 0);
  const RegistrationResult registration = register_clouds(
    source_map, empty, empty, target, target_normals, registration_options);
  if (!registration.success) {
    if (error != nullptr) {
      *error = registration.message;
    }
    const auto end = std::chrono::steady_clock::now();
    result->ms = std::chrono::duration<double>(end - begin).count() * 1000.0;
    return false;
  }

  const Eigen::Matrix4d refined_pose = registration.transform * init;
  result->iterations = registration.iterations;
  impl_->evaluate(registration.registered, &result->fitness_solved, &result->rmse_solved);
  if (options.verbose) {
    std::cout << "[计时] ICP " << take_lap() << " ms" << std::endl;
  }

  // ---- 4) 检查修正量与内点率，评估最终输出位姿 ----
  const Eigen::Vector3d shift = refined_pose.block<3, 1>(0, 3) - center;
  const double shift_xy = std::hypot(shift.x(), shift.y());
  const double shift_z = std::fabs(shift.z());
  const double shift_yaw = wrap_degrees(yaw_from_matrix(refined_pose) - yaw_from_matrix(init));
  const bool over_limit =
    shift_xy > std::min(options.max_shift_xy, options.max_refine_shift_xy) ||
    shift_z > std::min(options.max_shift_z, options.max_refine_shift_z) ||
    std::fabs(shift_yaw) > std::min(options.max_shift_yaw_deg, options.max_refine_yaw_deg);

  if (over_limit || result->fitness_solved < result->fitness_init - 0.01) {
    result->transform = init;
    result->fitness = result->fitness_init;
    result->rmse = result->rmse_init;
    std::ostringstream note;
    if (over_limit) {
      note << "ICP 修正量超限（xy " << shift_xy << " m / z " << shift_z << " m / yaw "
           << shift_yaw << " deg），保留 BTC 初值";
    } else {
      note << "ICP 内点率下降（" << result->fitness_solved << " < " << result->fitness_init
           << "），保留 BTC 初值";
    }
    result->note = note.str();
  } else {
    result->transform = refined_pose;
    result->fitness = result->fitness_solved;
    result->rmse = result->rmse_solved;
    result->source = "icp";
    result->shift = shift.norm();
    result->shift_yaw_deg = shift_yaw;
  }

  result->ok = result->fitness >= options.accept_fitness && result->rmse <= options.accept_rmse;
  const auto end = std::chrono::steady_clock::now();
  result->ms = std::chrono::duration<double>(end - begin).count() * 1000.0;
  return true;
}

}  // namespace fast_robust_icp
