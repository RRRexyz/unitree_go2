// 点云法向估计：kNN 邻域 PCA。
//
// 用途：本仓库的 PCD（ros2bag_extract 直接从雷达帧导出）只有 x/y/z 三个字段，
// 没有 normal_* 字段，而 RICP / RPPL 等"点到面"方法需要目标点云法向。
// 这里在核心库里自带一个估计器，避免为了一个法向引入 PCL 依赖。

#ifndef FAST_ROBUST_ICP_NORMAL_ESTIMATION_H
#define FAST_ROBUST_ICP_NORMAL_ESTIMATION_H

#include <Eigen/Core>

#include <string>

namespace fast_robust_icp
{

/// 用 k 近邻的邻域协方差矩阵最小特征向量估计法向。
///
/// 说明：
///   - 输出的法向是单位向量，但**朝向未统一**（可能指向平面两侧）。
///     点到面残差取的是平方，朝向不影响 ICP 结果，所以这里不做定向。
///   - 邻域内有效点少于 3 个时，该点法向退化为 (0, 0, 1)。
///   - 点数很多时用 OpenMP 并行（编译时开了 OpenMP 就生效）。
///
/// @param points      输入点云（3 x N）
/// @param k_neighbors 邻域点数（含自身），必须 >= 3；实际用 min(k, N)
/// @param normals     输出法向（3 x N，与输入同列数）
/// @param error       失败原因（可为 nullptr）
bool estimate_normals(
  const Eigen::Matrix3Xd & points,
  int k_neighbors,
  Eigen::Matrix3Xd * normals,
  std::string * error = nullptr);

}  // namespace fast_robust_icp

#endif  // FAST_ROBUST_ICP_NORMAL_ESTIMATION_H
