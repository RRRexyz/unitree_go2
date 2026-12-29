#include "go2_navigation/navigation_geometry.hpp"

#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace go2_navigation {

double wrap_yaw(double angle) {
    const double wrapped = std::remainder(angle, 2.0 * pi);
    return wrapped >= pi ? wrapped - 2.0 * pi : wrapped;
}

std::optional<Eigen::Matrix3d> horizontal_rotation(const Eigen::Vector3d& up,
                                                   const Eigen::Vector3d& x_reference) {
    if (!up.allFinite() || !x_reference.allFinite() || up.norm() < 1e-9) {
        return std::nullopt;
    }
    const Eigen::Vector3d z = up.normalized();
    Eigen::Vector3d x = x_reference - x_reference.dot(z) * z;
    if (x.norm() < 1e-6) {
        return std::nullopt;
    }
    x.normalize();
    Eigen::Matrix3d rotation;
    rotation.row(0) = x.transpose();
    rotation.row(1) = z.cross(x).transpose();
    rotation.row(2) = z.transpose();
    return rotation;
}

std::optional<PlanarPose> project_pose(const Transform& pose) {
    if (!pose.matrix().allFinite()) {
        return std::nullopt;
    }
    const Eigen::Vector2d forward = pose.linear().col(0).head<2>();
    if (forward.norm() < 1e-6) {
        return std::nullopt;
    }
    return PlanarPose{pose.translation().head<2>(), std::atan2(forward.y(), forward.x())};
}

Transform as_transform(const PlanarPose& pose) {
    Transform transform = Transform::Identity();
    transform.linear() = Eigen::AngleAxisd(pose.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    transform.translation().head<2>() = pose.position;
    return transform;
}

PlanarPose compose(const PlanarPose& parent, const PlanarPose& child) {
    return {parent.position + Eigen::Rotation2Dd(parent.yaw) * child.position,
            wrap_yaw(parent.yaw + child.yaw)};
}

PlanarPose inverse(const PlanarPose& pose) {
    return {Eigen::Rotation2Dd(-pose.yaw) * (-pose.position), wrap_yaw(-pose.yaw)};
}

ProjectionResidual projection_residual(const Transform& full_map_odom, const PlanarPose& map_odom,
                                       const PlanarPose& local_pose, double radius, double height) {
    ProjectionResidual residual;
    residual.tilt_deg = std::acos(std::clamp(full_map_odom.linear()(2, 2), -1.0, 1.0)) * 180.0 / pi;
    const Transform planar = as_transform(map_odom);
    const Transform local = as_transform(local_pose);
    const Eigen::Vector3d samples[] = {
        {0.0, 0.0, 0.0}, {radius, 0.0, height}, {-radius, 0.0, height},
        {0.0, radius, height}, {0.0, -radius, height}
    };
    for (const auto& sample : samples) {
        const Eigen::Vector3d point = local * sample;
        const Eigen::Vector2d error = (full_map_odom * point - planar * point).head<2>();
        residual.max_xy_error_m = std::max(residual.max_xy_error_m, error.norm());
    }
    return residual;
}

VelocityEstimator::VelocityEstimator(VelocityOptions options) : options_(options) {
    if (options_.window_size == 0 || !std::isfinite(options_.min_dt_s) ||
        !std::isfinite(options_.max_dt_s) || options_.min_dt_s <= 0.0 ||
        options_.max_dt_s < options_.min_dt_s || !std::isfinite(options_.max_linear_speed_mps) ||
        !std::isfinite(options_.max_yaw_rate_radps) || options_.max_linear_speed_mps <= 0.0 ||
        options_.max_yaw_rate_radps <= 0.0) {
        throw std::invalid_argument("Invalid velocity options");
    }
}

void VelocityEstimator::reset() {
    previous_stamp_.reset();
    window_.clear();
}

VelocityResult VelocityEstimator::update(std::int64_t stamp_ns, const PlanarPose& pose) {
    VelocityResult result;
    if (stamp_ns <= 0 || !pose.position.allFinite() || !std::isfinite(pose.yaw)) {
        reset();
        result.reason = "INVALID_POSE";
        return result;
    }
    if (!previous_stamp_) {
        previous_stamp_ = stamp_ns;
        previous_pose_ = pose;
        return result;
    }

    const double dt = static_cast<double>(stamp_ns - *previous_stamp_) * 1e-9;
    const Eigen::Vector2d displacement = pose.position - previous_pose_.position;
    const double delta_yaw = wrap_yaw(pose.yaw - previous_pose_.yaw);
    const double middle_yaw = previous_pose_.yaw + 0.5 * delta_yaw;
    previous_stamp_ = stamp_ns;
    previous_pose_ = pose;

    if (dt <= 0.0 || dt < options_.min_dt_s || dt > options_.max_dt_s) {
        window_.clear();
        result.reason = "INVALID_MEASUREMENT_INTERVAL";
        return result;
    }
    if (displacement.norm() / dt > options_.max_linear_speed_mps ||
        std::abs(delta_yaw / dt) > options_.max_yaw_rate_radps) {
        window_.clear();
        result.reason = "VELOCITY_OUTLIER";
        return result;
    }

    const Eigen::Vector2d local_speed = Eigen::Rotation2Dd(-middle_yaw) * displacement / dt;
    window_.emplace_back(local_speed.x(), local_speed.y(), delta_yaw / dt);
    if (window_.size() > options_.window_size) {
        window_.pop_front();
    }
    if (window_.size() < options_.window_size) {
        result.reason = "VELOCITY_WINDOW_WARMUP";
        return result;
    }
    for (const auto& sample : window_) {
        result.twist += sample;
    }
    result.twist /= static_cast<double>(window_.size());
    result.ready = true;
    result.reason = "OK";
    return result;
}

std::optional<GroundEstimate> estimate_ground(const PointCloud& points_in_odom,
                                              const Eigen::Vector3d& imu_origin,
                                              const GroundOptions& options) {
    if (!options.estimate) {
        return GroundEstimate{options.fixed_z_m, 0.0, 0};
    }
    const double expected = imu_origin.z() - options.imu_height_m;
    const double low = expected - options.search_half_height_m;
    const double high = expected + options.search_half_height_m;
    const auto bin_count = static_cast<std::size_t>(
        std::ceil((high - low) / options.bin_height_m));
    std::vector<std::size_t> histogram(bin_count, 0);
    std::vector<Eigen::Vector3d> candidates;
    for (const auto& point : points_in_odom) {
        const Eigen::Vector3d relative = point - imu_origin;
        const double range = relative.head<2>().norm();
        if (point.z() < low || point.z() > high || range < options.min_radius_m ||
            range > options.max_radius_m) {
            continue;
        }
        const auto bin = std::min(bin_count - 1, static_cast<std::size_t>(
            (point.z() - low) / options.bin_height_m));
        ++histogram[bin];
        candidates.push_back(relative);
    }
    if (candidates.size() < options.min_points) {
        return std::nullopt;
    }

    std::size_t peak = 0;
    std::size_t best_support = 0;
    for (std::size_t i = 0; i < bin_count; ++i) {
        const std::size_t support = histogram[i] + (i > 0 ? histogram[i - 1] : 0) +
                                    (i + 1 < bin_count ? histogram[i + 1] : 0);
        if (support > best_support) {
            best_support = support;
            peak = i;
        }
    }
    const double level = low + (static_cast<double>(peak) + 0.5) * options.bin_height_m - imu_origin.z();

    // Fit the height of a well-supported local plane at the IMU's horizontal projection.
    Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
    Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
    std::size_t support = 0;
    for (const auto& point : candidates) {
        if (std::abs(point.z() - level) > options.inlier_height_m) {
            continue;
        }
        const Eigen::Vector3d row(point.x(), point.y(), 1.0);
        normal.noalias() += row * row.transpose();
        rhs.noalias() += row * point.z();
        ++support;
    }
    if (support < options.min_points) {
        return std::nullopt;
    }
    const Eigen::FullPivLU<Eigen::Matrix3d> decomposition(normal);
    if (!decomposition.isInvertible()) {
        return std::nullopt;
    }
    const Eigen::Vector3d plane = decomposition.solve(rhs);
    const double slope = std::atan(plane.head<2>().norm()) * 180.0 / pi;
    const double ground_z = imu_origin.z() + plane.z();
    if (!plane.allFinite() || slope > options.max_slope_deg || ground_z < low || ground_z > high) {
        return std::nullopt;
    }
    return GroundEstimate{ground_z, slope, support};
}

ScanResult project_scan(const PointCloud& points_in_imu, const Transform& odom_imu,
                        const PlanarPose& odom_footprint, const Transform& imu_body,
                        const Transform& imu_lidar, const ScanOptions& options) {
    ScanResult result;
    result.ranges.assign(options.bins, std::numeric_limits<float>::infinity());
    const Transform footprint_odom = as_transform(inverse(odom_footprint));
    const Eigen::Vector3d sensor_in_footprint =
        footprint_odom * (odom_imu * imu_lidar.translation());
    result.footprint_scan.position = sensor_in_footprint.head<2>();
    const Transform body_imu = imu_body.inverse();

    PointCloud points_in_odom;
    points_in_odom.reserve(points_in_imu.size());
    for (const auto& point : points_in_imu) {
        if (!point.allFinite()) {
            continue;
        }
        ++result.finite_points;
        if (options.filter_self) {
            const Eigen::Vector3d body_point = body_imu * point;
            if ((body_point.array() >= options.self_min.array()).all() &&
                (body_point.array() <= options.self_max.array()).all()) {
                ++result.self_points;
                continue;
            }
        }
        points_in_odom.push_back(odom_imu * point);
    }
    if (result.finite_points < options.min_raw_points) {
        result.reason = "INSUFFICIENT_OBSERVATIONS";
        return result;
    }
    result.ground = estimate_ground(points_in_odom, odom_imu.translation(), options.ground);

    const double increment = 2.0 * pi / static_cast<double>(options.bins);
    std::vector<bool> observed(options.bins, false);
    for (const auto& point : points_in_odom) {
        const Eigen::Vector2d xy =
            (footprint_odom * point).head<2>() - result.footprint_scan.position;
        const double range = xy.norm();
        if (range < options.range_min || range > options.range_max) {
            continue;
        }
        const double angle = wrap_yaw(std::atan2(xy.y(), xy.x()));
        const auto bin = std::min(options.bins - 1,
            static_cast<std::size_t>(std::floor((angle + pi) / increment)));
        observed[bin] = true;
        ++result.observed_points;

        if (!result.ground) {
            continue;
        }
        const double height = point.z() - result.ground->z_m;
        if (height < options.min_height || height > options.max_height) {
            continue;
        }
        result.ranges[bin] = std::min(result.ranges[bin], static_cast<float>(range));
    }
    result.observed_bins = std::count(observed.begin(), observed.end(), true);
    result.obstacle_bins = std::count_if(result.ranges.begin(), result.ranges.end(),
                                       [](float range) { return std::isfinite(range); });
    if (result.observed_bins < options.min_observed_bins) {
        result.reason = "INSUFFICIENT_OBSERVATIONS";
        return result;
    }
    if (!result.ground) {
        result.reason = "GROUND_UNAVAILABLE";
        return result;
    }
    result.valid = true;
    result.reason = "OK";
    return result;
}

}  // namespace go2_navigation
