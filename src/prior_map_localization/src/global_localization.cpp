#include "global_localization.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include "common.hpp"
#include "fast_robust_icp/kdtree_index.h"
#include "fast_robust_icp/registration.h"
#include <Eigen/src/Geometry/Transform.h>
#include <pcl/common/point_tests.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

namespace {
// T_target_source 表示将点从 source 坐标系变换到 target 坐标系
// 将 map 系的地图转换到 body 系。
PointCloud transform_map_to_body(const PointCloud&        prior_map_in_map,
                                 const Eigen::Isometry3d& T_map_odom_guess,
                                 const Eigen::Isometry3d& T_odom_body) {
    const Eigen::Isometry3d T_body_map = (T_map_odom_guess * T_odom_body).inverse();

    PointCloud prior_map_in_body;
    pcl::transformPointCloud(prior_map_in_map, prior_map_in_body, T_body_map.matrix());
    prior_map_in_body.header.frame_id = "body";

    // PCL 会复制采集视点元数据，视点也要一起从 map 系变换到 body 系。
    prior_map_in_body.sensor_origin_.head<3>() =
        (T_body_map * prior_map_in_map.sensor_origin_.head<3>().cast<double>()).cast<float>();
    const Eigen::Quaterniond q_body_map(T_body_map.linear());
    prior_map_in_body.sensor_orientation_ =
        (q_body_map * prior_map_in_map.sensor_orientation_.cast<double>()).cast<float>();

    return prior_map_in_body;
}

// 裁剪已在 body 系下的地图，返回 body 系子图。
// fov_rad 是水平视野全角，fov_far 是 body 系前向 x 的上限（米）。
PointCloud crop_global_map_in_FOV(const PointCloud& prior_map_in_body, double fov_rad, double fov_far) {
    // 沿用上游的视野分界和严格不等式。
    constexpr double wide_fov_threshold_rad = 3.14;
    const bool       allow_rear             = fov_rad > wide_fov_threshold_rad;
    const double     half_fov_rad           = fov_rad / 2.0;

    PointCloud submap;
    submap.header              = prior_map_in_body.header;
    submap.sensor_origin_      = prior_map_in_body.sensor_origin_;
    submap.sensor_orientation_ = prior_map_in_body.sensor_orientation_;
    for (const auto& point : prior_map_in_body) {
        const double x = point.x;
        if (point.getVector3fMap().allFinite() && x < fov_far && (allow_rear || x > 0.0) &&
            std::abs(std::atan2(static_cast<double>(point.y), x)) < half_fov_rad) {
            submap.points.push_back(point);
        }
    }
    submap.width  = static_cast<std::uint32_t>(submap.size());
    submap.height = 1;
    return submap;
}

PointCloud voxel_downsample(const PointCloud& cloud, float leaf_size) {
    if (cloud.empty() || (!cloud.is_dense && std::none_of(cloud.begin(), cloud.end(), pcl::isFinite<Point>))) {
        return PointCloud(cloud, {});
    }

    pcl::VoxelGrid<Point> voxel_grid;
    // 滤波期间借用调用方的点云，避免复制整份输入。
    voxel_grid.setInputCloud(PointCloud::ConstPtr(&cloud, [](const PointCloud*) {}));
    voxel_grid.setLeafSize(leaf_size, leaf_size, leaf_size);

    PointCloud downsampled;
    voxel_grid.filter(downsampled);
    return downsampled;
}

Eigen::Matrix3Xd cloud_to_xyz(const PointCloud& cloud) {
    Eigen::Matrix3Xd xyz(3, static_cast<Eigen::Index>(cloud.size()));
    Eigen::Index     column = 0;
    for (const Point& point : cloud) {
        xyz.col(column) = point.getVector3fMap().cast<double>();
        ++column;
    }
    return xyz;
}
}  // namespace

std::optional<RegistrationAtScaleResult> registration_at_scale(const PointCloud&        scan,
                                                               const PointCloud&        submap,
                                                               const Eigen::Isometry3d& T_target_source_initial,
                                                               double                   scale,
                                                               double                   inlier_distance_m) {
    if (!std::isfinite(inlier_distance_m) || inlier_distance_m <= 0.0) {
        return std::nullopt;
    }

    constexpr double scan_voxel_size   = 0.1;
    constexpr double submap_voxel_size = 0.4;
    const double     scan_leaf_size    = scan_voxel_size * scale;
    const double     submap_leaf_size  = submap_voxel_size * scale;

    const Eigen::Matrix3Xd scan_xyz   = cloud_to_xyz(voxel_downsample(scan, static_cast<float>(scan_leaf_size)));
    const Eigen::Matrix3Xd submap_xyz = cloud_to_xyz(voxel_downsample(submap, static_cast<float>(submap_leaf_size)));
    // RICP 使用目标点云的 7 近邻距离初始化 Welsch 权重。
    if (scan_xyz.cols() < 3 || submap_xyz.cols() < 7 || !scan_xyz.allFinite() || !submap_xyz.allFinite()) {
        return std::nullopt;
    }

    fast_robust_icp::RegistrationOptions options;
    options.method     = fast_robust_icp::Method::RICP;
    options.use_init   = true;
    options.init_trans = T_target_source_initial.matrix();
    options.verbose    = false;

    const Eigen::Matrix3Xd empty(3, 0);
    const auto registration = fast_robust_icp::register_clouds(scan_xyz, empty, empty, submap_xyz, empty, options);
    if (!registration.success || !registration.transform.allFinite() ||
        registration.registered.cols() != scan_xyz.cols() || !registration.registered.allFinite()) {
        return std::nullopt;
    }

    const fast_robust_icp::KdTreeIndex submap_index(submap_xyz);
    const double                       inlier_distance_squared = inlier_distance_m * inlier_distance_m;
    Eigen::Index                       inlier_count            = 0;
    double                             squared_distance_sum    = 0.0;
    for (Eigen::Index column = 0; column < registration.registered.cols(); ++column) {
        double squared_distance = 0.0;
        submap_index.nearest(registration.registered.col(column), &squared_distance);
        if (squared_distance <= inlier_distance_squared) {
            ++inlier_count;
            squared_distance_sum += squared_distance;
        }
    }

    RegistrationAtScaleResult result;
    result.T_target_source = Eigen::Isometry3d(registration.transform);
    result.fitness         = static_cast<double>(inlier_count) / static_cast<double>(scan_xyz.cols());
    if (inlier_count > 0) {
        result.inlier_rmse = std::sqrt(squared_distance_sum / static_cast<double>(inlier_count));
    }
    return result;
}

bool try_update_map_odom_transform(const PointCloud&        prior_map_in_map,
                                   const PointCloud&        scan_in_body,
                                   const Eigen::Isometry3d& T_odom_body,
                                   double                   fov_rad,
                                   double                   fov_far,
                                   Eigen::Isometry3d&       T_map_odom,
                                   RegistrationAtScaleResult* quality) {
    constexpr double min_fitness       = 0.95;
    constexpr double max_inlier_rmse_m = 0.25;

    const PointCloud prior_map_in_body = transform_map_to_body(prior_map_in_map, T_map_odom, T_odom_body);
    const PointCloud submap_in_FOV     = crop_global_map_in_FOV(prior_map_in_body, fov_rad, fov_far);

    // 子图已在预测 body 系，粗配准从单位修正开始。
    const auto coarse = registration_at_scale(scan_in_body, submap_in_FOV, Eigen::Isometry3d::Identity(), 5.0);
    if (!coarse) {
        return false;
    }

    const auto fine = registration_at_scale(scan_in_body, submap_in_FOV, coarse->T_target_source, 1.0);
    if (fine && quality) {
        *quality = *fine;
    }
    if (!fine || !(fine->fitness > min_fitness && fine->inlier_rmse < max_inlier_rmse_m)) {
        return false;
    }

    // 将扫描到预测 body 系的修正复合到当前位姿，得到 odom 到 map 的变换。
    const Eigen::Isometry3d T_map_body_guess = T_map_odom * T_odom_body;
    T_map_odom                               = T_map_body_guess * fine->T_target_source * T_odom_body.inverse();
    return true;
}
