#include "fast_robust_icp/kdtree_index.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "fast_robust_icp/nanoflann.hpp"

namespace fast_robust_icp
{
namespace
{

/// nanoflann 的数据集适配器：把 3 x N 的 Eigen 矩阵直接当成点序列用
struct MatrixAdaptor
{
  const Eigen::Matrix3Xd & points;

  explicit MatrixAdaptor(const Eigen::Matrix3Xd & pts)
  : points(pts) {}

  std::size_t kdtree_get_point_count() const
  {
    return static_cast<std::size_t>(points.cols());
  }

  double kdtree_distance(const double * p1, const std::size_t idx_p2, std::size_t size) const
  {
    double sum = 0.0;
    for (std::size_t i = 0; i < size; ++i) {
      const double diff = p1[i] - points(static_cast<int>(i), static_cast<int>(idx_p2));
      sum += diff * diff;
    }
    return sum;
  }

  double kdtree_get_pt(const std::size_t idx, int dim) const
  {
    return points(dim, static_cast<int>(idx));
  }

  template<class BBOX>
  bool kdtree_get_bbox(BBOX &) const {return false;}
};

using IndexType = nanoflann::KDTreeSingleIndexAdaptor<
  nanoflann::L2_Simple_Adaptor<double, MatrixAdaptor>, MatrixAdaptor, 3, std::size_t>;

/// 半径搜索结果收集器。
/// 不用 nanoflann 自带的 RadiusResultSet：它内部用 std::make_pair<IndexType, DistanceType>
/// 显式指定模板参数，在 libstdc++ 9 上编译不过；这里的接口更小，也方便直接填 std::vector。
struct RadiusCollector
{
  double radius_squared;
  std::vector<std::size_t> & out;

  RadiusCollector(double radius_sq, std::vector<std::size_t> & output)
  : radius_squared(radius_sq), out(output) {}

  void init() {out.clear();}
  void clear() {out.clear();}
  std::size_t size() const {return out.size();}
  bool full() const {return false;}   ///< 半径搜索要把整棵树都看完
  void addPoint(double dist, std::size_t index)
  {
    if (dist <= radius_squared) {
      out.push_back(index);
    }
  }
  double worstDist() const {return radius_squared;}
};

}  // namespace

struct KdTreeIndex::Impl
{
  Impl(const Eigen::Matrix3Xd & points, int leaf_max_size)
  : adaptor(points),
    index(
    3, adaptor,
    nanoflann::KDTreeSingleIndexAdaptorParams(
      static_cast<std::size_t>(std::max(leaf_max_size, 1)), 3))
  {
    index.buildIndex();
  }

  MatrixAdaptor adaptor;
  IndexType index;
};

KdTreeIndex::KdTreeIndex(const Eigen::Matrix3Xd & points, int leaf_max_size)
: impl_(new Impl(points, leaf_max_size))
{
}

KdTreeIndex::~KdTreeIndex() = default;

std::size_t KdTreeIndex::size() const {return impl_->index.size();}

const Eigen::Matrix3Xd & KdTreeIndex::points() const {return impl_->adaptor.points;}

std::size_t KdTreeIndex::nearest(const Eigen::Vector3d & query, double * sq_distance) const
{
  if (impl_->index.size() == 0) {
    if (sq_distance != nullptr) {
      *sq_distance = std::numeric_limits<double>::infinity();
    }
    return 0;
  }

  std::size_t index = 0;
  double distance = std::numeric_limits<double>::infinity();
  nanoflann::KNNResultSet<double, std::size_t> result(1);
  result.init(&index, &distance);
  impl_->index.findNeighbors(result, query.data(), nanoflann::SearchParams());
  if (sq_distance != nullptr) {
    *sq_distance = distance;
  }
  return index;
}

void KdTreeIndex::knn(
  const Eigen::Vector3d & query, int k,
  std::vector<std::size_t> * indices, std::vector<double> * sq_distances) const
{
  if (indices == nullptr || sq_distances == nullptr) {
    return;
  }
  indices->clear();
  sq_distances->clear();

  const std::size_t count = impl_->index.size();
  if (count == 0 || k <= 0) {
    return;
  }

  const std::size_t wanted = std::min(static_cast<std::size_t>(k), count);
  std::vector<std::size_t> ids(wanted, 0);
  std::vector<double> dists(wanted, std::numeric_limits<double>::infinity());
  impl_->index.knnSearch(query.data(), wanted, ids.data(), dists.data());

  indices->assign(ids.begin(), ids.end());
  sq_distances->assign(dists.begin(), dists.end());
}

std::size_t KdTreeIndex::radius(
  const Eigen::Vector3d & query, double radius,
  std::vector<std::size_t> * indices) const
{
  if (indices == nullptr) {
    return 0;
  }
  indices->clear();
  if (impl_->index.size() == 0 || !(radius > 0.0)) {
    return 0;
  }

  RadiusCollector collector(radius * radius, *indices);
  impl_->index.findNeighbors(collector, query.data(), nanoflann::SearchParams());
  return indices->size();
}

}  // namespace fast_robust_icp
