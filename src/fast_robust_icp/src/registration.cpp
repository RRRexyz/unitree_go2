// 配准核心实现：把上游 main.cpp 的流程原样搬进来，只做参数化与返回值封装。
// 坐标系/缩放约定（与上游完全一致，方便直接对比 data/res/m3trans.txt）：
//   x_scaled = x_original / scale
//   center_align 时再做去均值：x_c = x_scaled - mean
//   算法内部求出的 res_trans 作用在"缩放坐标"上（已经含去均值修正）
//   所以原坐标变换 = res_trans，但平移部分乘回 scale；
//   对齐后的源点云 = scale * 算法输出的 X。

#include "fast_robust_icp/registration.h"

#include <sys/stat.h>
#include <sys/types.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "fast_robust_icp/FRICP.h"
#include "fast_robust_icp/ICP.h"
#include "fast_robust_icp/io_pc.h"
#include "fast_robust_icp/pcd_io.h"

namespace fast_robust_icp
{

const char * method_name(Method method)
{
  switch (method) {
    case Method::ICP:
      return "ICP";
    case Method::AA_ICP:
      return "AA-ICP";
    case Method::FICP:
      return "FICP";
    case Method::RICP:
      return "RICP";
    case Method::PPL:
      return "PPL";
    case Method::RPPL:
      return "RPPL";
    case Method::SparseICP:
      return "SparseICP";
    case Method::SICPPPL:
      return "SICPPPL";
  }
  return "UNKNOWN";
}

bool method_from_int(int value, Method * method)
{
  if (value < static_cast<int>(Method::ICP) || value > static_cast<int>(Method::SICPPPL)) {
    return false;
  }
  if (method != nullptr) {
    *method = static_cast<Method>(value);
  }
  return true;
}

bool method_from_string(const std::string & name, Method * method)
{
  // 允许 "3"、"RICP"、"robust_icp"、"AA-ICP" 等等写法
  std::string compact;
  for (char c : name) {
    const unsigned char uc = static_cast<unsigned char>(c);
    if (std::isalnum(uc)) {
      compact.push_back(static_cast<char>(std::tolower(uc)));
    }
  }
  if (compact.empty()) {
    return false;
  }
  if (compact.find_first_not_of("0123456789") == std::string::npos) {
    return method_from_int(std::stoi(compact), method);
  }

  struct Entry
  {
    const char * key;
    Method method;
  };
  static const Entry kTable[] = {
    {"icp", Method::ICP},
    {"aaicp", Method::AA_ICP},
    {"andersonicp", Method::AA_ICP},
    {"ficp", Method::FICP},
    {"fasticp", Method::FICP},
    {"ricp", Method::RICP},
    {"robusticp", Method::RICP},
    {"ppl", Method::PPL},
    {"pointtoplane", Method::PPL},
    {"rppl", Method::RPPL},
    {"robustppl", Method::RPPL},
    {"sparseicp", Method::SparseICP},
    {"sicp", Method::SparseICP},
    {"sicpppl", Method::SICPPPL},
    {"sparseppl", Method::SICPPPL},
  };
  for (const Entry & entry : kTable) {
    if (compact == entry.key) {
      if (method != nullptr) {
        *method = entry.method;
      }
      return true;
    }
  }
  return false;
}

namespace
{

/// 点到面方法需要目标点云法向
bool needs_target_normals(Method method)
{
  return method == Method::PPL || method == Method::RPPL || method == Method::SICPPPL;
}

bool is_method_aa(Method method)
{
  return method == Method::FICP || method == Method::RICP || method == Method::RPPL ||
         method == Method::AA_ICP;
}

/// 逐级创建目录（等价于 mkdir -p），已存在视为成功
bool make_directories(const std::string & path, std::string * error)
{
  if (path.empty()) {
    return true;
  }
  std::string current;
  std::size_t pos = 0;
  while (pos != std::string::npos) {
    pos = path.find('/', pos + 1);
    current = path.substr(0, pos);
    if (current.empty() || current == ".") {
      continue;
    }
    struct stat info
    {
    };
    if (stat(current.c_str(), &info) == 0) {
      if (!S_ISDIR(info.st_mode)) {
        if (error != nullptr) {
          *error = "输出路径 " + current + " 已存在但不是目录";
        }
        return false;
      }
      continue;
    }
    if (mkdir(current.c_str(), 0755) != 0) {
      if (error != nullptr) {
        *error = "无法创建输出目录 " + current;
      }
      return false;
    }
  }
  return true;
}

}  // namespace

RegistrationResult register_clouds(
  const Eigen::Matrix3Xd & source,
  const Eigen::Matrix3Xd & source_normals,
  const Eigen::Matrix3Xd & source_colors,
  const Eigen::Matrix3Xd & target,
  const Eigen::Matrix3Xd & target_normals,
  const RegistrationOptions & options)
{
  RegistrationResult result;
  result.method = options.method;

  // ---------------- 入参检查 ----------------
  if (source.cols() < 3) {
    result.message = "源点云点数太少（至少 3 个点）";
    return result;
  }
  if (target.cols() < 3) {
    result.message = "目标点云点数太少（至少 3 个点）";
    return result;
  }
  if (options.max_icp <= 0) {
    result.message = "max_icp 必须大于 0";
    return result;
  }
  if (options.nu_begin_k <= 0.0 || options.nu_end_k <= 0.0 || options.nu_alpha <= 0.0) {
    result.message = "nu_begin_k / nu_end_k / nu_alpha 必须大于 0";
    return result;
  }
  const bool want_normals = needs_target_normals(options.method);
  if (want_normals && target_normals.cols() != target.cols()) {
    result.message = std::string("方法 ") + method_name(options.method) +
      " 是点到面方法，但目标点云没有法向（或法向数量与点数不一致）";
    return result;
  }
  if (options.use_init &&
    (!options.init_trans.allFinite() || !(options.init_trans.block<3, 3>(0, 0).determinant() > 1e-9)))
  {
    result.message = "初值变换 init_trans 无效（含 NaN 或旋转部分不可逆）";
    return result;
  }

  // ---------------- 与上游 main.cpp 一致：统一缩放 + 去均值 ----------------
  Eigen::Matrix3Xd src = source;
  Eigen::Matrix3Xd tgt = target;
  const Eigen::Vector3d src_extent = src.rowwise().maxCoeff() - src.rowwise().minCoeff();
  const Eigen::Vector3d tgt_extent = tgt.rowwise().maxCoeff() - tgt.rowwise().minCoeff();
  const double scale = std::max(src_extent.norm(), tgt_extent.norm());
  if (!(scale > 0.0) || !std::isfinite(scale)) {
    result.message = "点云尺度为 0（点云退化成点/线），无法配准";
    return result;
  }
  src /= scale;
  tgt /= scale;

  Eigen::Vector3d source_mean = Eigen::Vector3d::Zero();
  Eigen::Vector3d target_mean = Eigen::Vector3d::Zero();
  if (options.center_align) {
    source_mean = src.rowwise().sum() / static_cast<double>(src.cols());
    target_mean = tgt.rowwise().sum() / static_cast<double>(tgt.cols());
    src.colwise() -= source_mean;
    tgt.colwise() -= target_mean;
  }

  // 初值：原始坐标系 -> 缩放+去均值坐标系
  //   t_scaled = t_original / scale + R * source_mean - target_mean
  // center_align=false 时两个均值都是 0，上式退化成 t_original / scale。
  Eigen::Matrix4d init_scaled = Eigen::Matrix4d::Identity();
  if (options.use_init) {
    init_scaled = options.init_trans;
    init_scaled.block<3, 1>(0, 3) /= scale;
    init_scaled.block<3, 1>(0, 3) +=
      init_scaled.block<3, 3>(0, 0) * source_mean - target_mean;
  }

  if (options.verbose) {
    std::cout << "source: 3x" << src.cols() << ", target: 3x" << tgt.cols() << std::endl;
    std::cout << "scale = " << scale << ", method = " << method_name(options.method)
              << ", center_align = " << (options.center_align ? "true" : "false") << std::endl;
    std::cout << "begin registration..." << std::endl;
  }

  // ---------------- 组装参数 ----------------
  ICP::Parameters pars;
  pars.max_icp = options.max_icp;
  pars.stop = options.stop;
  pars.anderson_m = options.anderson_m;
  pars.nu_begin_k = options.nu_begin_k;
  pars.nu_end_k = options.nu_end_k;
  pars.nu_alpha = options.nu_alpha;
  pars.print_energy = options.print_energy;
  pars.use_init = options.use_init;
  pars.init_trans = options.use_init ? Eigen::Matrix4d(init_scaled) : Eigen::Matrix4d::Identity();
  pars.has_groundtruth = false;

  SICP::Parameters spars;
  spars.p = options.sparse_p;
  spars.max_icp = options.max_icp;
  spars.stop = options.stop;
  spars.print_icpn = false;
  spars.init_trans = init_scaled;
  spars.has_groundtruth = false;

  // 算法会原地改动点云和法向，所以这里都传拷贝
  Eigen::Matrix3Xd X = src;
  Eigen::Matrix3Xd Y = tgt;
  // 点到面方法只需要目标法向，但上游会原地旋转源法向，因此即便没有源法向也要给一个 3xN 的占位矩阵
  Eigen::Matrix3Xd norm_src;
  if (source_normals.cols() == source.cols()) {
    norm_src = source_normals;
  } else {
    norm_src = Eigen::Matrix3Xd::Zero(3, source.cols());
  }
  Eigen::Matrix3Xd norm_tgt = target_normals;
  Eigen::Vector3d mean_s = source_mean;
  Eigen::Vector3d mean_t = target_mean;

  FRICP<3> fricp;
  Eigen::Matrix4d res_trans = Eigen::Matrix4d::Identity();
  double energy = 0.0;
  double gt_mse = 0.0;
  int iterations = 0;

  const auto begin_time = std::chrono::steady_clock::now();
  switch (options.method) {
    case Method::ICP: {
        pars.f = ICP::NONE;
        pars.use_AA = false;
        fricp.point_to_point(X, Y, mean_s, mean_t, pars);
        res_trans = pars.res_trans;
        energy = pars.convergence_energy;
        gt_mse = pars.convergence_gt_mse;
        // convergence_iter 是"跳出时的循环下标"，从 0 起算，加 1 才是真正跑过的迭代次数
        iterations = pars.convergence_iter + 1;
        break;
      }
    case Method::AA_ICP: {
        // 上游 AA_ICP 分支没有改 pars 的默认值（f=NONE、use_AA=false）
        AAICP::point_to_point_aaicp(X, Y, mean_s, mean_t, pars);
        res_trans = pars.res_trans;
        energy = pars.convergence_energy;
        gt_mse = pars.convergence_gt_mse;
        // convergence_iter 是"跳出时的循环下标"，从 0 起算，加 1 才是真正跑过的迭代次数
        iterations = pars.convergence_iter + 1;
        break;
      }
    case Method::FICP: {
        pars.f = ICP::NONE;
        pars.use_AA = true;
        fricp.point_to_point(X, Y, mean_s, mean_t, pars);
        res_trans = pars.res_trans;
        energy = pars.convergence_energy;
        gt_mse = pars.convergence_gt_mse;
        // convergence_iter 是"跳出时的循环下标"，从 0 起算，加 1 才是真正跑过的迭代次数
        iterations = pars.convergence_iter + 1;
        break;
      }
    case Method::RICP: {
        pars.f = ICP::WELSCH;
        pars.use_AA = true;
        fricp.point_to_point(X, Y, mean_s, mean_t, pars);
        res_trans = pars.res_trans;
        energy = pars.convergence_energy;
        gt_mse = pars.convergence_gt_mse;
        // convergence_iter 是"跳出时的循环下标"，从 0 起算，加 1 才是真正跑过的迭代次数
        iterations = pars.convergence_iter + 1;
        break;
      }
    case Method::PPL: {
        pars.f = ICP::NONE;
        pars.use_AA = false;
        fricp.point_to_plane(X, Y, norm_src, norm_tgt, mean_s, mean_t, pars);
        res_trans = pars.res_trans;
        energy = pars.convergence_energy;
        gt_mse = pars.convergence_gt_mse;
        // convergence_iter 是"跳出时的循环下标"，从 0 起算，加 1 才是真正跑过的迭代次数
        iterations = pars.convergence_iter + 1;
        break;
      }
    case Method::RPPL: {
        // 上游在这里把 nu_end_k 固定成 1/6，本包统一由参数 nu_end_k 控制（默认 1/(3*sqrt(3))）
        pars.f = ICP::WELSCH;
        pars.use_AA = true;
        fricp.point_to_plane_GN(X, Y, norm_src, norm_tgt, mean_s, mean_t, pars);
        res_trans = pars.res_trans;
        energy = pars.convergence_energy;
        gt_mse = pars.convergence_gt_mse;
        // convergence_iter 是"跳出时的循环下标"，从 0 起算，加 1 才是真正跑过的迭代次数
        iterations = pars.convergence_iter + 1;
        break;
      }
    case Method::SparseICP: {
        SICP::point_to_point(X, Y, mean_s, mean_t, spars);
        res_trans = spars.res_trans;
        // 上游 SICP::point_to_point 不写 total_iters，只能退回用外层 ICP 迭代次数
        iterations = spars.total_iters > 0 ? spars.total_iters : spars.convergence_iter;
        break;
      }
    case Method::SICPPPL: {
        SICP::point_to_plane(X, Y, norm_tgt, mean_s, mean_t, spars);
        res_trans = spars.res_trans;
        iterations = spars.total_iters > 0 ? spars.total_iters : spars.convergence_iter;
        break;
      }
    default: {
        result.message = "未知的配准方法";
        return result;
      }
  }
  const double duration =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - begin_time).count();

  if (res_trans.rows() != 4 || res_trans.cols() != 4) {
    result.message = "算法没有给出 4x4 结果变换";
    return result;
  }

  // ---------------- 结果还原到原始坐标系 ----------------
  // 算法里 T 的平移已含 (-R*source_mean + target_mean) 修正，
  // 因此 res_trans 作用在"缩放坐标"上，乘回 scale 即原始坐标。
  result.transform = Eigen::Matrix4d(res_trans);
  result.transform.block<3, 1>(0, 3) *= scale;
  result.scale = scale;
  result.source_mean = source_mean;
  result.target_mean = target_mean;

  // 对齐后的源点云：X 是"缩放坐标"下的对齐结果（已加回 target_mean）
  result.registered = scale * X;

  // 上游 point_to_point 不旋转法向（点到面会原地旋转 norm_src），这里统一用结果旋转量旋转原始法向
  if (source_normals.cols() == source.cols() && source_normals.cols() > 0) {
    result.registered_normals = result.transform.block<3, 3>(0, 0) * source_normals;
  }
  if (source_colors.cols() == source.cols() && source_colors.cols() > 0) {
    result.registered_colors = source_colors;
  }

  result.energy = energy;
  result.gt_mse = gt_mse;
  result.iterations = iterations;
  result.duration = duration;
  result.success = true;
  result.message = "ok";

  if (options.verbose) {
    std::cout << "Registration done! time = " << duration << " s, iterations = " << iterations
              << ", energy = " << energy << std::endl;
    std::cout << "result transformation:\n" << result.transform << std::endl;
  }
  return result;
}

bool read_transform_file(const std::string & path, Eigen::Matrix4d * transform, std::string * error)
{
  if (transform == nullptr) {
    if (error != nullptr) {
      *error = "内部错误：transform 指针为空";
    }
    return false;
  }
  std::ifstream input(path);
  if (!input.is_open()) {
    if (error != nullptr) {
      *error = "无法打开初值变换文件 " + path;
    }
    return false;
  }

  std::vector<double> values;
  std::string line;
  while (std::getline(input, line)) {
    const std::size_t first = line.find_first_not_of(" \t\r\n");
    if (first == std::string::npos || line[first] == '#') {
      continue;  // 空行或注释行
    }
    std::istringstream stream(line);
    double value = 0.0;
    while (stream >> value) {
      values.push_back(value);
    }
    if (values.size() >= 16) {
      break;
    }
  }
  if (values.size() < 16) {
    if (error != nullptr) {
      *error = "初值变换文件 " + path + " 中数字不足 16 个（需要 4x4 矩阵）";
    }
    return false;
  }
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      (*transform)(row, col) = values[static_cast<std::size_t>(row * 4 + col)];
    }
  }
  return true;
}

const char * cloud_format_name(CloudFormat format)
{
  switch (format) {
    case CloudFormat::kPly:
      return "ply";
    case CloudFormat::kObj:
      return "obj";
    case CloudFormat::kPcd:
      return "pcd";
  }
  return "ply";
}

bool detect_cloud_format(const std::string & path, CloudFormat * format, std::string * error)
{
  const std::size_t dot = path.find_last_of('.');
  std::string extension;
  if (dot != std::string::npos) {
    extension = path.substr(dot + 1);
  }
  std::transform(extension.begin(), extension.end(), extension.begin(), ::tolower);
  if (extension == "ply") {
    *format = CloudFormat::kPly;
    return true;
  }
  if (extension == "obj") {
    *format = CloudFormat::kObj;
    return true;
  }
  if (extension == "pcd") {
    *format = CloudFormat::kPcd;
    return true;
  }
  if (error != nullptr) {
    *error = "不支持的点云格式：" + path + "（支持 .ply / .obj / .pcd）";
  }
  return false;
}

bool read_point_cloud(
  const std::string & path, Eigen::Matrix3Xd * points, Eigen::Matrix3Xd * normals,
  Eigen::Matrix3Xd * colors, std::string * error)
{
  std::string local_error;
  std::string * err = error != nullptr ? error : &local_error;
  points->resize(3, 0);
  normals->resize(3, 0);
  colors->resize(3, 0);

  CloudFormat format = CloudFormat::kPly;
  if (!detect_cloud_format(path, &format, err)) {
    return false;
  }

  std::ifstream probe(path, std::ios::binary);
  if (!probe.is_open()) {
    *err = "无法打开点云文件：" + path;
    return false;
  }
  probe.close();

  if (format == CloudFormat::kPcd) {
    if (!read_pcd_file(path, points, normals, colors, err)) {
      return false;
    }
  } else {
    // io_pc.h 的 read_file：按扩展名读 ply / obj，返回 false 表示失败
    if (!read_file(*points, *normals, *colors, path)) {
      *err = "读取点云文件失败：" + path;
      return false;
    }
  }
  if (points->cols() == 0) {
    *err = "点云文件里没有读到点：" + path;
    return false;
  }
  return true;
}

bool save_result(
  const RegistrationResult & result, const std::string & out_dir, CloudFormat output_format,
  std::string * error)
{
  if (!result.success) {
    if (error != nullptr) {
      *error = "配准未成功，不写出结果文件";
    }
    return false;
  }
  if (out_dir.empty()) {
    if (error != nullptr) {
      *error = "输出目录为空";
    }
    return false;
  }
  if (!make_directories(out_dir, error)) {
    return false;
  }

  std::string dir = out_dir;
  if (dir.back() != '/') {
    dir += '/';
  }
  const std::string stem = "m" + std::to_string(static_cast<int>(result.method));

  // 变换矩阵：与上游 main.cpp 相同的输出格式（Eigen 默认精度）
  const std::string trans_path = dir + stem + "trans.txt";
  {
    std::ofstream out_trans(trans_path);
    if (!out_trans.is_open()) {
      if (error != nullptr) {
        *error = "无法写入 " + trans_path;
      }
      return false;
    }
    out_trans << result.transform << std::endl;
  }

  // 对齐后的点云：pcd 输入写二进制 PCD，其余写 ASCII PLY（与上游一致）
  const std::string cloud_path =
    dir + stem + "reg_pc." + cloud_format_name(output_format);
  Eigen::Matrix3Xd vertices = result.registered;
  Eigen::Matrix3Xd normals = result.registered_normals;
  Eigen::Matrix3Xd colors = result.registered_colors;
  const bool written = output_format == CloudFormat::kPcd ?
    write_pcd_file(cloud_path, vertices, normals, colors, error) :
    write_file(trans_path, vertices, normals, colors, cloud_path);
  if (!written) {
    if (error != nullptr && error->empty()) {
      *error = "无法写入 " + cloud_path;
    }
    return false;
  }
  return true;
}

}  // namespace fast_robust_icp
