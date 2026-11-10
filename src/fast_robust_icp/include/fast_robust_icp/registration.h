// 配准核心封装：把上游 FRICP 的 main.cpp 流程（缩放 -> 去均值 -> 初值变换 -> 方法分派）
// 收成一个与 ROS 无关的 C++ 接口，供节点复用，也方便单独做单元测试。
//
// 这个头文件刻意只依赖 Eigen，不包含 ICP.h / FRICP.h：
// 节点编译时只需要它，模板实现细节留在 registration.cpp 里编译一次。

#ifndef FAST_ROBUST_ICP_REGISTRATION_H
#define FAST_ROBUST_ICP_REGISTRATION_H

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <string>

namespace fast_robust_icp
{

/// 与上游 main.cpp 一致的方法枚举（编号即 launch 参数 method 的取值）
enum class Method : int
{
  ICP = 0,        ///< 标准 ICP（point-to-point）
  AA_ICP = 1,     ///< Anderson 加速 ICP
  FICP = 2,       ///< Fast ICP（点到点 + AA）
  RICP = 3,       ///< Robust ICP（Welsch 鲁棒核 + AA）
  PPL = 4,        ///< 点到面 ICP
  RPPL = 5,       ///< 鲁棒点到面 ICP
  SparseICP = 6,  ///< Sparse ICP（点到点）
  SICPPPL = 7,    ///< Sparse ICP（点到面）
};

/// 方法编号 -> 可读名字，如 "RICP"
const char * method_name(Method method);

/// 方法可读名字 -> 编号；无法识别时返回 false
bool method_from_string(const std::string & name, Method * method);

/// 方法编号是否合法（0 ~ 7）
bool method_from_int(int value, Method * method);

/// 配准参数，默认值与上游 ICP::Parameters / SICP::Parameters 保持一致
struct RegistrationOptions
{
  Method method = Method::RICP;

  /// 通用迭代控制
  int max_icp = 100;
  double stop = 1e-5;

  /// Anderson 加速度参数（FICP / RICP / RPPL / AA-ICP 使用）
  int anderson_m = 5;

  /// 鲁棒核退火参数：nu = nu_begin_k * median, 逐步收紧到 nu_end_k * median
  double nu_begin_k = 3.0;
  double nu_end_k = 1.0 / (3.0 * 1.7320508075688772);  // 1/(3*sqrt(3))，与上游一致
  double nu_alpha = 0.5;

  /// Sparse ICP 的 Lp 范数中的 p（上游 main.cpp 固定为 0.4）
  double sparse_p = 0.4;

  /// 是否做"去均值"预处理（上游 main.cpp 默认做，README 推荐）
  /// 关掉时相当于直接用缩放后的坐标求解，初值也按原坐标给出。
  bool center_align = true;

  /// 是否逐次迭代打印能量（上游 print_energy）
  bool print_energy = false;

  /// 初值变换（原始坐标系下的 4x4，行主序，平移为原单位）
  /// center_align=true 时内部会换算成缩放坐标下的等价初值。
  bool use_init = false;
  Eigen::Matrix4d init_trans = Eigen::Matrix4d::Identity();

  /// 是否打印上游风格的中间信息（scale、点数、耗时等）
  bool verbose = true;
};

/// 配准结果，点云列向量布局（3 x N）
struct RegistrationResult
{
  bool success = false;
  std::string message;
  Method method = Method::RICP;

  /// 预处理参数，便于调用方还原/复核
  double scale = 1.0;
  Eigen::Vector3d source_mean = Eigen::Vector3d::Zero();
  Eigen::Vector3d target_mean = Eigen::Vector3d::Zero();

  /// 原始坐标下的 source -> target 变换（对应上游 m<method>trans.txt 的内容）
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();

  /// 对齐后的源点云（原始坐标，已乘回 scale）与旋转后的法向/颜色
  Eigen::Matrix3Xd registered;
  Eigen::Matrix3Xd registered_normals;
  Eigen::Matrix3Xd registered_colors;

  /// 收敛信息：最终能量、迭代次数、ground-truth MSE（无真值时保持 0）
  /// Sparse ICP 的两种方法不输出能量，此时 energy 保持 0。
  double energy = 0.0;
  int iterations = 0;
  double gt_mse = 0.0;
  double duration = 0.0;  ///< 算法耗时（秒）
};

/// 执行配准。空点云 / 法向缺失（点到面方法）/ 非法参数通过 result.success=false 报告。
/// @param source 源点云（3 x N，一般坐标系即可）
/// @param source_normals 源法向（3 x N，可为空矩阵 0x0）
/// @param source_colors 源颜色（3 x N，可为空矩阵 0x0，仅用于写出 ply）
/// @param target 目标点云（3 x M）
/// @param target_normals 目标法向（3 x M，点到面方法必需）
RegistrationResult register_clouds(
  const Eigen::Matrix3Xd & source,
  const Eigen::Matrix3Xd & source_normals,
  const Eigen::Matrix3Xd & source_colors,
  const Eigen::Matrix3Xd & target,
  const Eigen::Matrix3Xd & target_normals,
  const RegistrationOptions & options);

/// 读取 4x4 变换文件（行主序，文本，允许 # 开头的注释行）
bool read_transform_file(
  const std::string & path,
  Eigen::Matrix4d * transform,
  std::string * error);

/// 点云文件格式（由扩展名决定）
enum class CloudFormat : int
{
  kPly = 0,  ///< .ply（ascii / binary / binary_little_endian 等，交给 io_pc.h）
  kObj = 1,  ///< .obj（交给 io_pc.h）
  kPcd = 2,  ///< .pcd（ascii / binary / binary_compressed，见 pcd_io.h）
};

/// 格式的可读名字，如 "ply" / "obj" / "pcd"
const char * cloud_format_name(CloudFormat format);

/// 按扩展名识别点云格式；不认识的扩展名返回 false 并给出错误信息
bool detect_cloud_format(
  const std::string & path,
  CloudFormat * format,
  std::string * error);

/// 读取点云文件（按扩展名分派到 io_pc.h 或 pcd_io.h）。
/// 法向 / 颜色不存在时对应矩阵为 3 x 0。
bool read_point_cloud(
  const std::string & path,
  Eigen::Matrix3Xd * points,
  Eigen::Matrix3Xd * normals,
  Eigen::Matrix3Xd * colors,
  std::string * error);

/// 按上游 main.cpp 的命名写出 m<method>trans.txt 与对齐后的点云。
/// 点云后缀跟随输入格式：kPcd 写 m<method>reg_pc.pcd（binary PCD），
/// kPly / kObj 写 m<method>reg_pc.ply（与上游一致）。
/// @param out_dir 输出目录；为空时直接返回 false 并给出错误信息
bool save_result(
  const RegistrationResult & result,
  const std::string & out_dir,
  CloudFormat output_format,
  std::string * error);

}  // namespace fast_robust_icp

#endif  // FAST_ROBUST_ICP_REGISTRATION_H
