// nanoflann KD-tree 的轻量封装：给法向估计和配准质量评估用。
//
// 与 ICP.h 里的纳米 flann 适配器不同，这里：
//   - 直接索引外部 3xN 的 Eigen 矩阵，不做任何点云拷贝（大地图也就一份内存）；
//   - 用 pimpl 把 nanoflann 的模板细节藏在 .cpp 里，节点编译时不需要它。
//
// 生命周期约定：被索引的矩阵必须比本对象活得久，内部只保存引用。

#ifndef FAST_ROBUST_ICP_KDTREE_INDEX_H
#define FAST_ROBUST_ICP_KDTREE_INDEX_H

#include <Eigen/Core>

#include <cstddef>
#include <memory>
#include <vector>

namespace fast_robust_icp
{

class KdTreeIndex
{
public:
  /// @param points 被索引的点云（3 x N，列向量布局），必须比本对象活得久
  /// @param leaf_max_size KD-tree 叶子节点容量，越大建树越快、查询略慢
  explicit KdTreeIndex(const Eigen::Matrix3Xd & points, int leaf_max_size = 10);
  ~KdTreeIndex();

  KdTreeIndex(const KdTreeIndex &) = delete;
  KdTreeIndex & operator=(const KdTreeIndex &) = delete;

  std::size_t size() const;
  const Eigen::Matrix3Xd & points() const;

  /// 最近邻：返回点索引，sq_distance 写平方距离；点云为空时返回 0、距离为 inf。
  std::size_t nearest(const Eigen::Vector3d & query, double * sq_distance) const;

  /// k 近邻（包含查询点自身，结果按距离升序）。
  /// k 大于点数时按实际点数返回；indices / sq_distances 会被清空后填入。
  void knn(
    const Eigen::Vector3d & query, int k,
    std::vector<std::size_t> * indices, std::vector<double> * sq_distances) const;

  /// 半径搜索：返回与 query 距离不超过 radius（米）的所有点索引（顺序不保证）。
  std::size_t radius(
    const Eigen::Vector3d & query, double radius,
    std::vector<std::size_t> * indices) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace fast_robust_icp

#endif  // FAST_ROBUST_ICP_KDTREE_INDEX_H
