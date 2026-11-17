#include "fast_robust_icp/normal_estimation.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cstddef>
#include <vector>

#include "fast_robust_icp/kdtree_index.h"

namespace fast_robust_icp
{

bool estimate_normals(
  const Eigen::Matrix3Xd & points,
  int k_neighbors,
  Eigen::Matrix3Xd * normals,
  std::string * error)
{
  if (normals == nullptr) {
    if (error != nullptr) {
      *error = "estimate_normals: normals 输出指针为空";
    }
    return false;
  }
  if (k_neighbors < 3) {
    if (error != nullptr) {
      *error = "estimate_normals: k_neighbors 必须 >= 3";
    }
    return false;
  }

  const int count = static_cast<int>(points.cols());
  normals->resize(3, count);
  if (count == 0) {
    return true;
  }

  const std::size_t k = std::min<std::size_t>(static_cast<std::size_t>(k_neighbors),
      static_cast<std::size_t>(count));

  KdTreeIndex index(points);

#ifdef _OPENMP
  #pragma omp parallel
#endif
  {
    std::vector<std::size_t> indices;
    std::vector<double> sq_distances;
    indices.reserve(k);
    sq_distances.reserve(k);

#ifdef _OPENMP
    #pragma omp for schedule(dynamic, 256)
#endif
    for (int i = 0; i < count; ++i) {
      index.knn(points.col(i), static_cast<int>(k), &indices, &sq_distances);
      if (indices.size() < 3) {
        // 邻域退化（极少见）：给一个固定方向，保证矩阵尺寸一致
        normals->col(i) = Eigen::Vector3d(0.0, 0.0, 1.0);
        continue;
      }

      Eigen::Vector3d mean = Eigen::Vector3d::Zero();
      for (std::size_t j = 0; j < indices.size(); ++j) {
        mean += points.col(static_cast<int>(indices[j]));
      }
      mean /= static_cast<double>(indices.size());

      Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
      for (std::size_t j = 0; j < indices.size(); ++j) {
        const Eigen::Vector3d diff = points.col(static_cast<int>(indices[j])) - mean;
        covariance += diff * diff.transpose();
      }

      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
      if (solver.info() != Eigen::Success) {
        normals->col(i) = Eigen::Vector3d(0.0, 0.0, 1.0);
        continue;
      }
      // 特征值升序排列，最小特征值对应的特征向量就是平面法向
      const Eigen::Vector3d normal = solver.eigenvectors().col(0);
      const double norm = normal.norm();
      normals->col(i) = norm > 1e-12 ? Eigen::Vector3d(normal / norm) :
        Eigen::Vector3d(0.0, 0.0, 1.0);
    }
  }

  return true;
}

}  // namespace fast_robust_icp
