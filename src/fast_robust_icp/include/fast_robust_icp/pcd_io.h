// PCD 文件读写（Point Cloud Data，PCL 的文本/二进制格式）
//
// 只依赖 Eigen 与标准库：不链接 PCL，避免给这个包引入重依赖。
// 支持的 DATA 类型：
//   - ascii             纯文本，值用空白分隔
//   - binary            每个点一条定长记录（小端）
//   - binary_compressed 按字段分块后用 LZF 压缩（LZF 由 liblzf 移植而来，BSD 许可）
// 支持的字段：
//   - x / y / z（FLOAT32 或 FLOAT64，必需）
//   - 法向：normal_x|nx / normal_y|ny / normal_z|nz（可选）
//   - 颜色：rgb / rgba（打包在 4 字节里，TYPE 可以是 F 或 U），或分开的 r / g / b（可选）
//   其它字段（intensity、curvature、_ 填充等）会被跳过。
//
// 与 io_pc.h 的约定保持一致：点云是 3 x N 的列向量布局，颜色分量为 0~255。

#ifndef FAST_ROBUST_ICP_PCD_IO_H
#define FAST_ROBUST_ICP_PCD_IO_H

#include <Eigen/Core>

#include <string>

namespace fast_robust_icp
{

/// 读取 PCD 文件。可用 nullptr 跳过法向或颜色。缺失的字段输出 3 x 0 矩阵。
bool read_pcd_file(
  const std::string & filename,
  Eigen::Matrix3Xd * vertices,
  Eigen::Matrix3Xd * normals,
  Eigen::Matrix3Xd * colors,
  std::string * error);

/// 写出 binary 格式的 PCD（字段：x y z [normal_x normal_y normal_z] [rgb]），
/// 可直接被 PCL 的 pcl::io::loadPCDFile 读取。
bool write_pcd_file(
  const std::string & filename,
  const Eigen::Matrix3Xd & vertices,
  const Eigen::Matrix3Xd & normals,
  const Eigen::Matrix3Xd & colors,
  std::string * error);

}  // namespace fast_robust_icp

#endif  // FAST_ROBUST_ICP_PCD_IO_H
