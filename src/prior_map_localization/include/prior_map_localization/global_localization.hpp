#pragma once

#include "common.hpp"
#include <Eigen/Geometry>
#include <limits>
#include <optional>

struct RegistrationAtScaleResult {
    Eigen::Isometry3d T_target_source = Eigen::Isometry3d::Identity();
    double            fitness         = 0.0;  // 内点数占降采样后扫描点数的比例
    double            inlier_rmse     = std::numeric_limits<double>::infinity();  // 米
};

// 执行单档点到点 RICP 配准。初值和结果均将扫描坐标变换到子图坐标。
// 调用方保证 scale 为有效的正体素边长倍率。inlier_distance_m 是评分用的距离门限。
// 求解失败时返回 std::nullopt。无内点时内点率为零，内点 RMSE 为无穷大。
std::optional<RegistrationAtScaleResult> registration_at_scale(const PointCloud&        scan,
                                                               const PointCloud&        submap,
                                                               const Eigen::Isometry3d& T_target_source_initial,
                                                               double                   scale,
                                                               double                   inlier_distance_m = 0.3);

bool try_update_map_odom_transform(const PointCloud&        prior_map_in_map,
                                   const PointCloud&        scan_in_body,
                                   const Eigen::Isometry3d& T_odom_body,
                                   double                   fov_rad,
                                   double                   fov_far,
                                   Eigen::Isometry3d&       T_map_odom,
                                   RegistrationAtScaleResult* quality = nullptr);
