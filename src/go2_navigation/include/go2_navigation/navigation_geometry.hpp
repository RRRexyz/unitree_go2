#ifndef GO2_NAVIGATION_NAVIGATION_GEOMETRY_HPP_
#define GO2_NAVIGATION_NAVIGATION_GEOMETRY_HPP_

#include <Eigen/Geometry>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace go2_navigation {

constexpr double pi = 3.14159265358979323846;
using Transform = Eigen::Isometry3d;
using PointCloud = std::vector<Eigen::Vector3d>;

struct PlanarPose {
    Eigen::Vector2d position = Eigen::Vector2d::Zero();
    double yaw = 0.0;
};

double wrap_yaw(double angle);
std::optional<Eigen::Matrix3d> horizontal_rotation(const Eigen::Vector3d& up,
                                                   const Eigen::Vector3d& x_reference = Eigen::Vector3d::UnitX());
std::optional<PlanarPose> project_pose(const Transform& pose);
Transform as_transform(const PlanarPose& pose);
PlanarPose compose(const PlanarPose& parent, const PlanarPose& child);
PlanarPose inverse(const PlanarPose& pose);

struct ProjectionResidual {
    double tilt_deg = 0.0;
    double max_xy_error_m = 0.0;
};

ProjectionResidual projection_residual(const Transform& full_map_odom, const PlanarPose& map_odom,
                                       const PlanarPose& local_pose, double radius, double height);

struct VelocityOptions {
    double min_dt_s = 0.02;
    double max_dt_s = 0.30;
    double max_linear_speed_mps = 3.0;
    double max_yaw_rate_radps = 4.0;
    std::size_t window_size = 3;
};

struct VelocityResult {
    Eigen::Vector3d twist = Eigen::Vector3d::Zero();
    bool ready = false;
    std::string reason = "WAIT_FIRST_POSE";
};

class VelocityEstimator {
public:
    explicit VelocityEstimator(VelocityOptions options);
    VelocityResult update(std::int64_t stamp_ns, const PlanarPose& pose);
    void reset();

private:
    VelocityOptions options_;
    std::optional<std::int64_t> previous_stamp_;
    PlanarPose previous_pose_;
    std::deque<Eigen::Vector3d> window_;
};

struct GroundOptions {
    bool estimate = true;
    double fixed_z_m = 0.0;
    double imu_height_m = 0.49;
    double search_half_height_m = 0.25;
    double min_radius_m = 0.55;
    double max_radius_m = 3.5;
    double bin_height_m = 0.035;
    double inlier_height_m = 0.08;
    std::size_t min_points = 80;
    double max_slope_deg = 10.0;
};

struct GroundEstimate {
    double z_m = 0.0;
    double slope_deg = 0.0;
    std::size_t support = 0;
};

std::optional<GroundEstimate> estimate_ground(const PointCloud& points_in_odom,
                                              const Eigen::Vector3d& imu_origin,
                                              const GroundOptions& options);

struct ScanOptions {
    std::size_t bins = 720;
    double range_min = 0.3;
    double range_max = 20.0;
    double min_height = 0.08;
    double max_height = 0.80;
    bool filter_self = true;
    Eigen::Vector3d self_min = Eigen::Vector3d(-0.42, -0.25, -0.35);
    Eigen::Vector3d self_max = Eigen::Vector3d(0.42, 0.25, 0.55);
    std::size_t min_raw_points = 100;
    std::size_t min_observed_bins = 36;
    GroundOptions ground;
};

struct ScanResult {
    PlanarPose footprint_scan;
    std::vector<float> ranges;
    std::optional<GroundEstimate> ground;
    std::size_t finite_points = 0;
    std::size_t self_points = 0;
    std::size_t observed_points = 0;
    std::size_t observed_bins = 0;
    std::size_t obstacle_bins = 0;
    bool valid = false;
    std::string reason;
};

ScanResult project_scan(const PointCloud& points_in_imu, const Transform& odom_imu,
                        const PlanarPose& odom_footprint, const Transform& imu_body,
                        const Transform& imu_lidar, const ScanOptions& options);

}  // namespace go2_navigation
#endif
