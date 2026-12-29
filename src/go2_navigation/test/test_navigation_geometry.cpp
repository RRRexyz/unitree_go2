#include "go2_navigation/navigation_geometry.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <limits>

using namespace go2_navigation;

namespace {
Transform rigid(const Eigen::Vector3d& translation, double roll, double pitch, double yaw) {
    Transform value = Transform::Identity();
    value.translation() = translation;
    value.linear() = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                      Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                      Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
    return value;
}

void expect_pose(const PlanarPose& pose, double x, double y, double yaw) {
    EXPECT_NEAR(pose.position.x(), x, 1e-10);
    EXPECT_NEAR(pose.position.y(), y, 1e-10);
    EXPECT_NEAR(wrap_yaw(pose.yaw - yaw), 0.0, 1e-10);
}
}  // namespace

TEST(StageB1, GravityAlignmentAndMountLeverArm) {
    const Eigen::Vector3d up = Eigen::Vector3d(-0.38, -0.02, 0.92).normalized();
    const auto rotation = horizontal_rotation(up);
    ASSERT_TRUE(rotation);
    EXPECT_TRUE(((*rotation) * up).isApprox(Eigen::Vector3d::UnitZ(), 1e-12));
    EXPECT_NEAR(rotation->determinant(), 1.0, 1e-12);
    EXPECT_FALSE(horizontal_rotation(up, up));

    Transform local_align = Transform::Identity();
    local_align.linear() = *rotation;
    local_align.translation() = Eigen::Vector3d(0.3, -0.4, 0.5);
    const Transform imu_body = rigid({-0.25, 0.04, -0.35}, 0.09, -0.38, 0.03);
    const Transform expected_local = rigid({2.0, 1.0, 0.30}, -0.15, 0.21, pi / 6.0);
    const Transform local_imu = local_align.inverse() * expected_local * imu_body.inverse();
    const auto local = project_pose(local_align * local_imu * imu_body);
    ASSERT_TRUE(local);
    expect_pose(*local, 2.0, 1.0, pi / 6.0);

    const Transform map_align = rigid({-1.0, 0.0, 1.5}, 0.1, 0.4, 0.0);
    const Transform expected_global = rigid({10.0, 5.0, 0.40}, 0.11, -0.17, pi / 2.0);
    const Transform global_imu = map_align.inverse() * expected_global * imu_body.inverse();
    const auto global = project_pose(map_align * global_imu * imu_body);
    ASSERT_TRUE(global);
    const auto correction = compose(*global, inverse(*local));
    expect_pose(correction, 9.866025403784439, 2.767949192431123, pi / 3.0);
    expect_pose(compose(correction, *local), 10.0, 5.0, pi / 2.0);
    EXPECT_FALSE(project_pose(rigid({0.0, 0.0, 0.0}, 0.0, pi / 2.0, 0.0)));
}

TEST(StageB2, LocalVelocityIndependentOfGlobalCorrectionsAndYawWrap) {
    VelocityOptions options;
    options.window_size = 3;
    VelocityEstimator estimator(options);
    for (int k = 0; k < 5; ++k) {
        PlanarPose local{{-0.1 * k, 0.0}, wrap_yaw(pi - 0.03 + 0.02 * k)};
        PlanarPose global{{5.0 + local.position.x() + (k >= 2 ? 1.0 : 0.0), 2.0},
                          wrap_yaw(local.yaw + (k >= 2 ? 0.5 : 0.0))};
        const auto correction = compose(global, inverse(local));
        const auto composed = compose(correction, local);
        EXPECT_TRUE(composed.position.isApprox(global.position));
        EXPECT_NEAR(wrap_yaw(composed.yaw - global.yaw), 0.0, 1e-10);
        const auto result = estimator.update(1000000000LL + k * 100000000LL, local);
        if (k < 3) {
            EXPECT_FALSE(result.ready);
        } else {
            ASSERT_TRUE(result.ready);
            EXPECT_NEAR(result.twist.x(), 1.0, 0.002);
            EXPECT_NEAR(result.twist.z(), 0.2, 1e-10);
        }
    }
    const PlanarPose pose{{-0.4, 0.0}, -pi + 0.05};
    auto duplicate = estimator.update(1400000000LL, pose);
    EXPECT_FALSE(duplicate.ready);
    EXPECT_EQ(duplicate.reason, "INVALID_MEASUREMENT_INTERVAL");
    auto gap = estimator.update(1900000000LL, pose);
    EXPECT_FALSE(gap.ready);
    auto jump = estimator.update(2000000000LL, {{20.0, 0.0}, 0.0});
    EXPECT_FALSE(jump.ready);
    EXPECT_EQ(jump.reason, "VELOCITY_OUTLIER");
    estimator.reset();
    EXPECT_FALSE(estimator.update(1000000000LL, pose).ready);
}

TEST(StageB2, FullCorrectionResidual) {
    PlanarPose planar{{10.0, 5.0}, 0.1};
    PlanarPose local{{2.0, 1.0}, 0.4};
    auto residual = projection_residual(as_transform(planar), planar, local, 5.0, 0.4);
    EXPECT_NEAR(residual.max_xy_error_m, 0.0, 1e-10);
    const Transform full = rigid({10.0, 5.0, 0.2}, 0.0, 0.15, 0.1);
    residual = projection_residual(full, planar, local, 5.0, 0.4);
    EXPECT_NEAR(residual.tilt_deg, 0.15 * 180.0 / pi, 1e-10);
    EXPECT_GT(residual.max_xy_error_m, 0.01);
}

TEST(StageB3, TiltedCloudUsesRealLidarOriginAndNearestReturn) {
    const Transform odom_imu = rigid({2.1, 1.1, 0.55}, 0.2, -0.3, 0.4);
    const Transform odom_body = rigid({2.0, 1.0, 0.30}, 0.1, -0.1, pi / 6.0);
    const Transform imu_body = odom_imu.inverse() * odom_body;
    const Transform imu_lidar = rigid({0.1, -0.05, 0.12}, -0.02, 0.03, 0.0);
    const auto footprint = *project_pose(odom_body);
    const Eigen::Vector3d lidar = odom_imu * imu_lidar.translation();
    const Eigen::Vector2d origin = (as_transform(footprint).inverse() * lidar).head<2>();

    const double angle = 0.123;
    PointCloud points;
    const auto add = [&](double distance, double a, double height) {
        Eigen::Vector3d point = as_transform(footprint) *
            Eigen::Vector3d(origin.x() + distance * std::cos(a), origin.y() + distance * std::sin(a), height);
        points.push_back(odom_imu.inverse() * point);
    };
    add(2.0, angle, 0.4);
    add(1.0, angle, 0.4);
    add(0.6, angle, 0.01);
    add(0.7, angle, 1.20);
    add(21.0, angle, 0.4);
    points.push_back(imu_body * Eigen::Vector3d(0.0, 0.0, 0.0));
    points.emplace_back(std::numeric_limits<double>::quiet_NaN(), 1.0, 1.0);
    ScanOptions options;
    options.ground.estimate = false;
    options.min_raw_points = 1;
    options.min_observed_bins = 1;
    const auto scan = project_scan(points, odom_imu, footprint, imu_body, imu_lidar, options);
    ASSERT_TRUE(scan.valid);
    EXPECT_TRUE(scan.footprint_scan.position.isApprox(origin, 1e-12));
    const auto bin = static_cast<std::size_t>((angle + pi) / (2.0 * pi / 720.0));
    ASSERT_EQ(scan.ranges.size(), 720u);
    EXPECT_NEAR(scan.ranges[bin], 1.0, 1e-6);
    EXPECT_EQ(scan.obstacle_bins, 1u);
    EXPECT_TRUE(std::isinf(scan.ranges[0]));
    EXPECT_EQ(scan.self_points, 1u);

    options.filter_self = false;
    const auto seam = project_scan({{-1.0, 0.0, 0.4}, {-2.0, -0.0, 0.4}},
        Transform::Identity(), PlanarPose{}, Transform::Identity(), Transform::Identity(), options);
    EXPECT_EQ(seam.obstacle_bins, 1u);
    EXPECT_NEAR(seam.ranges.front(), 1.0, 1e-6);
    EXPECT_TRUE(std::isinf(seam.ranges.back()));
}

TEST(StageB3, ValidGroundObservationMayHaveNoObstacle) {
    const Transform odom_imu = rigid({0.0, 0.0, 0.49}, 0.15, 0.3, 0.2);
    PointCloud points;
    for (double x = -2.0; x <= 2.0; x += 0.15) {
        for (double y = -2.0; y <= 2.0; y += 0.15) {
            points.push_back(odom_imu.inverse() * Eigen::Vector3d(x, y, 0.0));
        }
    }
    ScanOptions options;
    options.filter_self = false;
    const auto scan = project_scan(points, odom_imu, PlanarPose{}, Transform::Identity(),
                                   Transform::Identity(), options);
    ASSERT_TRUE(scan.valid);
    ASSERT_TRUE(scan.ground);
    EXPECT_NEAR(scan.ground->z_m, 0.0, 1e-10);
    EXPECT_EQ(scan.obstacle_bins, 0u);
    EXPECT_FALSE(project_scan({}, odom_imu, PlanarPose{}, Transform::Identity(),
                             Transform::Identity(), options).valid);
}
