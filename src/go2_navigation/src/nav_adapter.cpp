#include "go2_navigation/alignment.hpp"
#include "go2_navigation/navigation_geometry.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <fast_lio/msg/tracking_status.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <prior_map_localization/msg/tracking_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <map>
#include <memory>
#include <stdexcept>
#include <unordered_set>

namespace go2_navigation {
namespace {

using Stamp = std::int64_t;
using SteadyClock = std::chrono::steady_clock;
using Odometry = nav_msgs::msg::Odometry;
using Cloud = sensor_msgs::msg::PointCloud2;
using StampedGravity = geometry_msgs::msg::Vector3Stamped;
using StampedTransform = geometry_msgs::msg::TransformStamped;
using Scan = sensor_msgs::msg::LaserScan;
using LioTracking = fast_lio::msg::TrackingStatus;
using PriorTracking = prior_map_localization::msg::TrackingStatus;
constexpr Stamp nanoseconds_per_second = 1000000000LL;

std::optional<Stamp> stamp_ns(const builtin_interfaces::msg::Time& stamp) {
    if (stamp.sec < 0 || stamp.nanosec >= nanoseconds_per_second) {
        return std::nullopt;
    }
    const Stamp value = static_cast<Stamp>(stamp.sec) * nanoseconds_per_second + stamp.nanosec;
    return value > 0 ? std::optional<Stamp>(value) : std::nullopt;
}

builtin_interfaces::msg::Time stamp_message(Stamp stamp) {
    builtin_interfaces::msg::Time message;
    message.sec = static_cast<std::int32_t>(stamp / nanoseconds_per_second);
    message.nanosec = static_cast<std::uint32_t>(stamp % nanoseconds_per_second);
    return message;
}

template <class Vector, class Quaternion>
std::optional<Transform> read_transform(const Vector& translation, const Quaternion& rotation) {
    const Eigen::Vector3d t(translation.x, translation.y, translation.z);
    const Eigen::Quaterniond q(rotation.w, rotation.x, rotation.y, rotation.z);
    if (!t.allFinite() || !q.coeffs().allFinite() || std::abs(q.norm() - 1.0) > 0.01) {
        return std::nullopt;
    }
    Transform value = Transform::Identity();
    value.translation() = t;
    value.linear() = q.normalized().toRotationMatrix();
    return value;
}

geometry_msgs::msg::Quaternion quaternion_message(const Eigen::Matrix3d& rotation) {
    const Eigen::Quaterniond q(rotation);
    geometry_msgs::msg::Quaternion result;
    result.x = q.x();
    result.y = q.y();
    result.z = q.z();
    result.w = q.w();
    return result;
}

StampedTransform transform_message(const Transform& value, const std::string& parent,
                                   const std::string& child, Stamp stamp) {
    StampedTransform message;
    message.header.stamp = stamp_message(stamp);
    message.header.frame_id = parent;
    message.child_frame_id = child;
    message.transform.translation.x = value.translation().x();
    message.transform.translation.y = value.translation().y();
    message.transform.translation.z = value.translation().z();
    message.transform.rotation = quaternion_message(value.linear());
    return message;
}

float read_float(const std::uint8_t* data, bool swap_bytes) {
    float result;
    if (swap_bytes) {
        std::reverse_copy(data, data + sizeof(float), reinterpret_cast<std::uint8_t*>(&result));
    } else {
        std::memcpy(&result, data, sizeof(float));
    }
    return result;
}

// FAST-LIO's body clouds have FLOAT32 XYZ fields. Respect field offsets, row padding
// and byte order instead of assuming the layout of a particular PCL point type.
std::optional<PointCloud> read_cloud(const Cloud& cloud) {
    const std::uint64_t row_bytes = std::uint64_t{cloud.width} * cloud.point_step;
    const std::uint64_t data_bytes = std::uint64_t{cloud.row_step} * cloud.height;
    if (cloud.width == 0 || cloud.height == 0 || cloud.point_step < sizeof(float) ||
        cloud.row_step < row_bytes || cloud.data.size() != data_bytes) {
        return std::nullopt;
    }
    const std::array<std::string, 3> axes{{"x", "y", "z"}};
    std::array<std::size_t, 3> offsets;
    for (std::size_t i = 0; i < axes.size(); ++i) {
        const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(),
            [&](const auto& item) { return item.name == axes[i]; });
        if (field == cloud.fields.end() || field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
            field->count != 1 || field->offset > cloud.point_step - sizeof(float)) {
            return std::nullopt;
        }
        offsets[i] = field->offset;
    }
    const std::uint16_t marker = 1;
    const bool swap_bytes = cloud.is_bigendian != (*reinterpret_cast<const std::uint8_t*>(&marker) == 0);
    PointCloud points;
    points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
    for (std::size_t row = 0; row < cloud.height; ++row) {
        const auto* data = cloud.data.data() + row * cloud.row_step;
        for (std::size_t column = 0; column < cloud.width; ++column, data += cloud.point_step) {
            points.emplace_back(read_float(data + offsets[0], swap_bytes),
                                read_float(data + offsets[1], swap_bytes),
                                read_float(data + offsets[2], swap_bytes));
        }
    }
    return points;
}

struct StreamHealth {
    bool valid = false;
    Stamp stamp = 0;
    SteadyClock::time_point received;
    std::string reason = "WAITING";

    void accept(Stamp measurement) {
        valid = true;
        stamp = measurement;
        received = SteadyClock::now();
        reason = "OK";
    }

    void reject(const std::string& failure) {
        valid = false;
        reason = failure;
    }

    double age(SteadyClock::time_point now) const {
        return stamp > 0 ? std::chrono::duration<double>(now - received).count() : -1.0;
    }

    bool fresh(SteadyClock::time_point now, double timeout, Stamp latest_stamp) const {
        return valid && age(now) <= timeout && latest_stamp >= stamp &&
               static_cast<double>(latest_stamp - stamp) * 1e-9 <= timeout;
    }
};

struct Frame {
    std::optional<Transform> odometry;
    std::optional<Eigen::Vector3d> up;
    std::optional<Transform> lidar_in_imu;
    std::optional<Transform> localization;
    Cloud::ConstSharedPtr cloud;
    std::optional<Transform> odom_imu;
    std::optional<PlanarPose> odom_footprint;
    bool local_attempted = false;
    bool global_attempted = false;
    bool scan_attempted = false;
};

struct Counts {
    std::uint64_t odometry = 0, gravity = 0, extrinsic = 0, cloud = 0, localization = 0;
    std::uint64_t odom_output = 0, scan_output = 0, global_output = 0;
    std::uint64_t duplicate_odom = 0, duplicate_global = 0, old_messages = 0, invalid = 0;
    std::uint64_t unmatched_cloud = 0, unmatched_global = 0, unmatched_odom = 0;
    std::uint64_t invalid_scans = 0, invalid_velocity = 0;
};
}  // namespace

class NavAdapter final : public rclcpp::Node {
public:
    NavAdapter() : Node("nav_adapter"), velocity_(read_velocity_options()) {
        const auto alignment_file = declare_parameter<std::string>("alignment_file", "");
        const auto prior_map = declare_parameter<std::string>("prior_map_pcd", "");
        if (alignment_file.empty()) {
            throw std::invalid_argument("alignment_file must refer to the generated map alignment.yaml");
        }
        alignment_ = load_alignment(alignment_file, prior_map);
        imu_body_ = read_body_calibration();
        body_calibration_verified_ = declare_parameter<bool>("body_calibration_verified", false);
        recovery_enabled_ = declare_parameter<bool>("tracking_recovery", false);
        initial_imu_height_m_ = positive("initial_imu_height_m", 0.49);
        max_gravity_drift_deg_ = positive("max_gravity_drift_deg", 5.0);
        max_pose_jump_m_ = positive("max_pose_jump_m", 0.75);
        max_pose_jump_rad_ = positive("max_pose_jump_rad", 0.70);
        max_local_gap_s_ = positive("max_local_gap_s", 0.30);
        local_timeout_s_ = positive("local_timeout_s", 0.30);
        scan_timeout_s_ = positive("scan_timeout_s", 0.30);
        global_timeout_s_ = positive("global_timeout_s", 0.50);
        cache_duration_s_ = positive("cache_duration_s", 5.0);
        cache_size_ = positive_count("cache_size", 100);
        max_global_tilt_deg_ = positive("max_global_tilt_deg", 8.0);
        max_projection_error_m_ = positive("max_projection_error_m", 0.20);
        projection_radius_m_ = positive("projection_radius_m", 5.0);
        projection_height_m_ = positive("projection_height_m", 0.40);
        nominal_scan_time_s_ = positive("nominal_scan_time_s", 0.10);
        scan_options_ = read_scan_options();
        if (cache_duration_s_ < std::max({local_timeout_s_, scan_timeout_s_, global_timeout_s_})) {
            throw std::invalid_argument("cache_duration_s must cover the stream freshness thresholds");
        }

        const auto qos = rclcpp::QoS(20).reliable().durability_volatile();
        odom_pub_ = create_publisher<Odometry>("/odom_nav", qos);
        scan_pub_ = create_publisher<Scan>("/scan", rclcpp::SensorDataQoS());
        status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/nav_adapter/status", 10);
        tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
        std::vector<StampedTransform> static_transforms;
        static_transforms.push_back(transform_message(alignment_.map_nav_map, "map_nav", "map", 0));
        if (declare_parameter<bool>("publish_body_to_base_link", true)) {
            static_transforms.push_back(transform_message(imu_body_, "body", "base_link", 0));
        }
        static_tf_->sendTransform(static_transforms);

        odom_sub_ = create_subscription<Odometry>("/Odometry", qos,
            [this](Odometry::ConstSharedPtr message) { on_odometry(*message); });
        localization_sub_ = create_subscription<Odometry>("/localization", qos,
            [this](Odometry::ConstSharedPtr message) { on_localization(*message); });
        gravity_sub_ = create_subscription<StampedGravity>("/lio/gravity", qos,
            [this](StampedGravity::ConstSharedPtr message) { on_gravity(*message); });
        extrinsic_sub_ = create_subscription<StampedTransform>("/lio/lidar_in_body", qos,
            [this](StampedTransform::ConstSharedPtr message) { on_extrinsic(*message); });
        cloud_sub_ = create_subscription<Cloud>("/cloud_registered_body", qos,
            [this](Cloud::ConstSharedPtr message) { on_cloud(std::move(message)); });
        if (recovery_enabled_) {
            const auto latched = rclcpp::QoS(1).reliable().transient_local();
            lio_tracking_sub_ = create_subscription<LioTracking>("/fast_lio/tracking_status", latched,
                [this](LioTracking::ConstSharedPtr state) { on_lio_tracking(*state); });
            prior_tracking_sub_ = create_subscription<PriorTracking>("/prior_map_localization/tracking_status", latched,
                [this](PriorTracking::ConstSharedPtr state) { on_prior_tracking(*state); });
            restart_lio_ = create_client<std_srvs::srv::Trigger>("/fast_lio/restart_tracking");
        }
        status_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] { publish_status(); });
        local_health_.reason = "WAIT_ODOMETRY_AND_GRAVITY";
        global_health_.reason = "WAIT_LOCALIZATION";
        scan_health_.reason = "WAIT_BODY_CLOUD_AND_EXTRINSIC";
        RCLCPP_INFO(get_logger(), "Navigation adapter loaded map %s, body calibration %s; waiting for LIO state",
                    alignment_.map_version.c_str(), body_calibration_verified_ ? "verified" : "provisional (replay)");
    }

private:
    bool local_tracking(SteadyClock::time_point now) const {
        return !recovery_enabled_ || (lio_state_ && lio_state_->state == LioTracking::TRACKING &&
            lio_state_->first_valid_ns > 0 && now - lio_received_ < std::chrono::milliseconds(750));
    }

    bool map_tracking(SteadyClock::time_point now) const {
        return !recovery_enabled_ || (local_tracking(now) && prior_state_ &&
            prior_state_->state == PriorTracking::TRACKING && prior_state_->request_id != 0 &&
            prior_state_->session_id == lio_state_->session_id && prior_state_->epoch == lio_state_->epoch &&
            now - prior_received_ < std::chrono::milliseconds(750));
    }

    void on_lio_tracking(const LioTracking& status) {
        if (status.session_id.empty() || retired_lio_.count(status.session_id) ||
            (lio_state_ && lio_state_->session_id == status.session_id && status.sequence <= lio_state_->sequence)) {
            return;
        }
        const bool changed = !lio_state_ || lio_state_->session_id != status.session_id ||
            lio_state_->epoch != status.epoch || lio_state_->state != status.state;
        if (lio_state_ && lio_state_->session_id != status.session_id) {
            retired_lio_.insert(lio_state_->session_id);
        }
        lio_state_ = status;
        lio_received_ = SteadyClock::now();
        if (changed) {
            frames_.clear();
            velocity_.reset();
            velocity_result_ = {};
            odom_camera_init_.reset();
            previous_local_pose_.reset();
            last_ground_.reset();
            last_received_odom_ = 0;
            last_scan_attempt_ = 0;
            local_health_ = {};
            global_health_ = {};
            scan_health_ = {};
            reset_required_ = false;
            reset_reason_.clear();
            publish_status();
        }
    }

    void on_prior_tracking(const PriorTracking& status) {
        if (status.instance_id.empty() || retired_prior_.count(status.instance_id) ||
            (prior_state_ && prior_state_->instance_id == status.instance_id && status.sequence <= prior_state_->sequence)) {
            return;
        }
        const bool changed = !prior_state_ || prior_state_->instance_id != status.instance_id ||
            prior_state_->generation != status.generation || prior_state_->state != status.state;
        if (prior_state_ && prior_state_->instance_id != status.instance_id) {
            retired_prior_.insert(prior_state_->instance_id);
        }
        prior_state_ = status;
        prior_received_ = SteadyClock::now();
        if (changed) {
            global_health_ = {};
            for (auto& entry : frames_) {
                entry.second.localization.reset();
                entry.second.global_attempted = false;
            }
            publish_status();
        }
    }

    double positive(const std::string& name, double value) {
        const double parameter = declare_parameter<double>(name, value);
        if (!std::isfinite(parameter) || parameter <= 0.0) {
            throw std::invalid_argument("Invalid positive parameter " + name);
        }
        return parameter;
    }

    std::size_t positive_count(const std::string& name, int value) {
        const auto parameter = declare_parameter<std::int64_t>(name, value);
        if (parameter <= 0 || parameter > 100000) {
            throw std::invalid_argument("Invalid count parameter " + name);
        }
        return static_cast<std::size_t>(parameter);
    }

    Eigen::Vector3d vector_parameter(const std::string& name, const std::vector<double>& initial) {
        const auto values = declare_parameter<std::vector<double>>(name, initial);
        if (values.size() != 3 || !std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); })) {
            throw std::invalid_argument("Invalid vector parameter " + name);
        }
        return Eigen::Vector3d(values[0], values[1], values[2]);
    }

    VelocityOptions read_velocity_options() {
        VelocityOptions options;
        options.min_dt_s = positive("velocity.min_dt_s", 0.01);
        options.max_dt_s = positive("velocity.max_dt_s", 0.30);
        options.max_linear_speed_mps = positive("velocity.max_linear_speed_mps", 3.0);
        options.max_yaw_rate_radps = positive("velocity.max_yaw_rate_radps", 4.0);
        options.window_size = positive_count("velocity.window_size", 3);
        return options;
    }

    Transform read_body_calibration() {
        Transform transform = Transform::Identity();
        transform.translation() = vector_parameter("body_in_imu_translation", {});
        const auto q = declare_parameter<std::vector<double>>("body_in_imu_quaternion_xyzw", std::vector<double>{});
        if (q.size() != 4) {
            throw std::invalid_argument("body_in_imu_quaternion_xyzw must have four components");
        }
        const Eigen::Quaterniond rotation(q[3], q[0], q[1], q[2]);
        if (!rotation.coeffs().allFinite() || std::abs(rotation.norm() - 1.0) > 1e-6) {
            throw std::invalid_argument("body_in_imu_quaternion_xyzw must be normalized");
        }
        transform.linear() = rotation.normalized().toRotationMatrix();
        return transform;
    }

    ScanOptions read_scan_options() {
        ScanOptions result;
        result.bins = positive_count("scan.bins", 720);
        result.range_min = positive("scan.range_min", 0.30);
        result.range_max = positive("scan.range_max", 20.0);
        result.min_height = positive("scan.min_height", 0.08);
        result.max_height = positive("scan.max_height", 0.80);
        result.filter_self = declare_parameter<bool>("scan.filter_self", true);
        result.self_min = vector_parameter("scan.self_min", {-0.42, -0.25, -0.35});
        result.self_max = vector_parameter("scan.self_max", {0.42, 0.25, 0.55});
        result.min_raw_points = positive_count("scan.min_raw_points", 100);
        result.min_observed_bins = positive_count("scan.min_observed_bins", 36);
        auto& ground = result.ground;
        ground.estimate = declare_parameter<bool>("ground.estimate", true);
        ground.fixed_z_m = declare_parameter<double>("ground.fixed_z_m", 0.0);
        ground.imu_height_m = initial_imu_height_m_;
        ground.search_half_height_m = positive("ground.search_half_height_m", 0.25);
        ground.min_radius_m = positive("ground.min_radius_m", 0.55);
        ground.max_radius_m = positive("ground.max_radius_m", 3.5);
        ground.bin_height_m = positive("ground.bin_height_m", 0.035);
        ground.inlier_height_m = positive("ground.inlier_height_m", 0.08);
        ground.min_points = positive_count("ground.min_points", 80);
        ground.max_slope_deg = positive("ground.max_slope_deg", 10.0);
        if (result.bins < 4 || result.min_observed_bins > result.bins ||
            result.range_min >= result.range_max || result.min_height >= result.max_height ||
            (result.self_min.array() >= result.self_max.array()).any() || !std::isfinite(ground.fixed_z_m) ||
            ground.min_radius_m >= ground.max_radius_m || ground.bin_height_m > ground.search_half_height_m ||
            ground.search_half_height_m / ground.bin_height_m > 10000.0 || ground.max_slope_deg >= 90.0) {
            throw std::invalid_argument("Invalid scan or ground parameters");
        }
        return result;
    }

    Frame* pending_frame(Stamp stamp) {
        if (reset_required_ ||
            (recovery_enabled_ && (!local_tracking(SteadyClock::now()) || stamp < lio_state_->first_valid_ns)) ||
            (last_received_odom_ > stamp &&
             static_cast<double>(last_received_odom_ - stamp) * 1e-9 > cache_duration_s_)) {
            ++counts_.old_messages;
            return nullptr;
        }
        return &frames_[stamp];
    }

    void trim_cache() {
        while (!frames_.empty()) {
            const auto oldest = frames_.begin();
            if (frames_.size() <= cache_size_ &&
                (last_received_odom_ <= oldest->first ||
                 static_cast<double>(last_received_odom_ - oldest->first) * 1e-9 <= cache_duration_s_)) {
                break;
            }
            const auto& frame = oldest->second;
            counts_.unmatched_odom += frame.odometry && !frame.local_attempted;
            counts_.unmatched_cloud += frame.cloud && !frame.scan_attempted;
            counts_.unmatched_global += frame.localization && !frame.global_attempted;
            frames_.erase(oldest);
        }
    }

    void require_reset(const std::string& reason) {
        reset_required_ = true;
        reset_reason_ = reason;
        frames_.clear();
        velocity_.reset();
        velocity_result_ = {};
        local_health_.reject(reason);
        scan_health_.reject(reason);
        global_health_.reject(reason);
        RCLCPP_ERROR(get_logger(), "Navigation alignment session invalidated: %s", reason.c_str());
    }

    void on_odometry(const Odometry& message) {
        ++counts_.odometry;
        const auto stamp = stamp_ns(message.header.stamp);
        const auto pose = read_transform(message.pose.pose.position, message.pose.pose.orientation);
        if (!stamp || !pose || message.header.frame_id != "camera_init" || message.child_frame_id != "body") {
            ++counts_.invalid;
            local_health_.reject("INVALID_ODOMETRY");
            velocity_.reset();
            velocity_result_ = {};
            return;
        }
        if (reset_required_) {
            return;
        }
        if (recovery_enabled_ && (!local_tracking(SteadyClock::now()) || *stamp < lio_state_->first_valid_ns)) {
            ++counts_.old_messages;
            return;
        }
        if (*stamp < last_received_odom_) {
            require_reset("ODOMETRY_TIME_BACKWARD");
            return;
        }
        if (*stamp == last_received_odom_) {
            ++counts_.duplicate_odom;
            velocity_.reset();
            velocity_result_ = {Eigen::Vector3d::Zero(), false, "DUPLICATE_ODOMETRY"};
            return;
        }
        last_received_odom_ = *stamp;
        auto* frame = pending_frame(*stamp);
        if (frame) {
            frame->odometry = *pose;
            process(*stamp);
        }
        trim_cache();
    }

    void on_gravity(const StampedGravity& message) {
        ++counts_.gravity;
        const auto stamp = stamp_ns(message.header.stamp);
        const Eigen::Vector3d gravity(message.vector.x, message.vector.y, message.vector.z);
        if (!stamp || message.header.frame_id != "camera_init" || !gravity.allFinite() ||
            gravity.norm() < 8.0 || gravity.norm() > 12.0) {
            ++counts_.invalid;
            local_health_.reject("INVALID_GRAVITY");
            velocity_.reset();
            velocity_result_ = {};
            return;
        }
        if (auto* frame = pending_frame(*stamp)) {
            if (!frame->up) {
                frame->up = -gravity.normalized();
            }
            process(*stamp);
        }
        trim_cache();
    }

    void on_extrinsic(const StampedTransform& message) {
        ++counts_.extrinsic;
        const auto stamp = stamp_ns(message.header.stamp);
        const auto value = read_transform(message.transform.translation, message.transform.rotation);
        if (!stamp || !value || message.header.frame_id != "body" || message.child_frame_id != "livox_frame") {
            ++counts_.invalid;
            scan_health_.reject("INVALID_LIDAR_EXTRINSIC");
            return;
        }
        if (auto* frame = pending_frame(*stamp)) {
            if (!frame->lidar_in_imu) {
                frame->lidar_in_imu = *value;
            }
            process(*stamp);
        }
        trim_cache();
    }

    void on_localization(const Odometry& message) {
        ++counts_.localization;
        const auto stamp = stamp_ns(message.header.stamp);
        const auto pose = read_transform(message.pose.pose.position, message.pose.pose.orientation);
        if (!stamp || !pose || message.header.frame_id != "map" || message.child_frame_id != "body") {
            ++counts_.invalid;
            global_health_.reject("INVALID_LOCALIZATION");
            return;
        }
        if (recovery_enabled_ && (!map_tracking(SteadyClock::now()) || *stamp < prior_state_->first_valid_ns)) {
            ++counts_.old_messages;
            return;
        }
        if (*stamp <= global_health_.stamp) {
            ++counts_.duplicate_global;
            return;
        }
        if (auto* frame = pending_frame(*stamp)) {
            if (frame->localization) {
                ++counts_.duplicate_global;
                return;
            }
            frame->localization = *pose;
            process(*stamp);
        }
        trim_cache();
    }

    void on_cloud(Cloud::ConstSharedPtr message) {
        ++counts_.cloud;
        const auto stamp = stamp_ns(message->header.stamp);
        if (!stamp || message->header.frame_id != "body") {
            ++counts_.invalid;
            scan_health_.reject("INVALID_CLOUD_FRAME");
            return;
        }
        if (*stamp <= last_scan_attempt_) {
            ++counts_.old_messages;
            return;
        }
        if (auto* frame = pending_frame(*stamp)) {
            if (!frame->cloud) {
                frame->cloud = std::move(message);
            }
            process(*stamp);
        }
        trim_cache();
    }

    bool establish_alignment(const Frame& frame) {
        const auto rotation = horizontal_rotation(*frame.up);
        if (!rotation) {
            local_health_.reject("INVALID_HORIZONTAL_REFERENCE");
            return false;
        }
        Transform transform = Transform::Identity();
        transform.linear() = *rotation;
        // XY origin is the initial control center projection, Z origin is the
        // estimated initial ground level. This transform stays fixed for the session.
        const Eigen::Vector3d control_center = (*frame.odometry) * imu_body_.translation();
        transform.translation().head<2>() = -((*rotation) * control_center).head<2>();
        transform.translation().z() = initial_imu_height_m_ -
                                      ((*rotation) * frame.odometry->translation()).z();
        odom_camera_init_ = transform;
        frozen_up_ = *frame.up;
        RCLCPP_INFO(get_logger(), "Frozen odom_nav gravity alignment: up=(%.6f, %.6f, %.6f)",
                    frozen_up_.x(), frozen_up_.y(), frozen_up_.z());
        return true;
    }

    // Returns false if the session was invalidated and the frame cache was cleared.
    bool process_local(Stamp stamp, Frame& frame) {
        frame.local_attempted = true;
        if (stamp <= local_health_.stamp) {
            ++counts_.old_messages;
            return true;
        }
        if (!odom_camera_init_ && !establish_alignment(frame)) {
            return true;
        }
        gravity_drift_deg_ = std::acos(std::clamp(frozen_up_.dot(*frame.up), -1.0, 1.0)) * 180.0 / pi;
        if (gravity_drift_deg_ > max_gravity_drift_deg_) {
            local_health_.reject("GRAVITY_DRIFT");
            velocity_.reset();
            velocity_result_ = {};
            return true;
        }
        const Transform odom_imu = (*odom_camera_init_) * (*frame.odometry);
        const auto planar = project_pose(odom_imu * imu_body_);
        if (!planar) {
            local_health_.reject("INVALID_FORWARD_PROJECTION");
            velocity_.reset();
            velocity_result_ = {};
            return true;
        }
        if (previous_local_pose_ &&
            ((planar->position - previous_local_pose_->position).norm() > max_pose_jump_m_ ||
             std::abs(wrap_yaw(planar->yaw - previous_local_pose_->yaw)) > max_pose_jump_rad_)) {
            require_reset("LOCAL_POSE_JUMP");
            return false;
        }
        const bool local_gap = local_health_.stamp > 0 &&
            static_cast<double>(stamp - local_health_.stamp) * 1e-9 > max_local_gap_s_;
        if (local_gap) {
            velocity_.reset();
        }
        velocity_result_ = velocity_.update(stamp, *planar);
        if (!velocity_result_.ready) {
            ++counts_.invalid_velocity;
        }
        frame.odom_imu = odom_imu;
        frame.odom_footprint = *planar;
        previous_local_pose_ = *planar;

        Odometry message;
        message.header.frame_id = "odom_nav";
        message.child_frame_id = "base_footprint";
        message.header.stamp = stamp_message(stamp);
        message.pose.pose.position.x = planar->position.x();
        message.pose.pose.position.y = planar->position.y();
        message.pose.pose.orientation = quaternion_message(as_transform(*planar).linear());
        message.twist.twist.linear.x = velocity_result_.twist.x();
        message.twist.twist.linear.y = velocity_result_.twist.y();
        message.twist.twist.angular.z = velocity_result_.twist.z();
        // The source covariance and finite-difference velocity covariance have
        // not been calibrated. All axes carry conservative unknown variances.
        for (std::size_t i = 0; i < 6; ++i) {
            message.pose.covariance[i * 6 + i] = 1e6;
            message.twist.covariance[i * 6 + i] = 1e6;
        }
        tf_->sendTransform(transform_message(as_transform(*planar), "odom_nav", "base_footprint", stamp));
        odom_pub_->publish(message);
        ++counts_.odom_output;
        local_health_.accept(stamp);
        if (local_gap) {
            local_health_.reject("LOCAL_MEASUREMENT_GAP");
        }
        return true;
    }

    void process_global(Stamp stamp, Frame& frame) {
        frame.global_attempted = true;
        if (stamp <= global_health_.stamp) {
            ++counts_.old_messages;
            return;
        }
        const auto global = project_pose(alignment_.map_nav_map * (*frame.localization) * imu_body_);
        if (!global) {
            global_health_.reject("INVALID_GLOBAL_PROJECTION");
            return;
        }
        const PlanarPose map_odom = compose(*global, inverse(*frame.odom_footprint));
        const Transform full_map_odom = alignment_.map_nav_map * (*frame.localization) *
                                        frame.odom_imu->inverse();
        projection_ = projection_residual(full_map_odom, map_odom, *frame.odom_footprint,
                                          projection_radius_m_, projection_height_m_);
        tf_->sendTransform(transform_message(as_transform(map_odom), "map_nav", "odom_nav", stamp));
        ++counts_.global_output;
        global_health_.accept(stamp);
        if (projection_.tilt_deg > max_global_tilt_deg_ || projection_.max_xy_error_m > max_projection_error_m_) {
            global_health_.reject("GLOBAL_PROJECTION_RESIDUAL");
        }
    }

    void process_scan(Stamp stamp, Frame& frame) {
        frame.scan_attempted = true;
        if (stamp <= last_scan_attempt_) {
            frame.cloud.reset();
            ++counts_.old_messages;
            return;
        }
        const double dt = static_cast<double>(stamp - last_scan_attempt_) * 1e-9;
        last_scan_attempt_ = stamp;
        auto points = read_cloud(*frame.cloud);
        frame.cloud.reset();
        if (!points) {
            ++counts_.invalid_scans;
            scan_health_.reject("INVALID_POINTCLOUD_LAYOUT");
            return;
        }
        const auto started = SteadyClock::now();
        ScanResult projected = project_scan(*points, *frame.odom_imu, *frame.odom_footprint,
                                          imu_body_, *frame.lidar_in_imu, scan_options_);
        scan_processing_ms_ = std::chrono::duration<double, std::milli>(SteadyClock::now() - started).count();
        last_ground_ = projected.ground;
        finite_points_ = projected.finite_points;
        self_points_ = projected.self_points;
        observed_bins_ = projected.observed_bins;
        obstacle_bins_ = projected.obstacle_bins;
        if (!projected.valid) {
            ++counts_.invalid_scans;
            scan_health_.reject(projected.reason);
            return;
        }
        Scan message;
        message.header.frame_id = "scan_nav";
        message.header.stamp = stamp_message(stamp);
        message.angle_min = -pi;
        const double increment = 2.0 * pi / static_cast<double>(scan_options_.bins);
        message.angle_increment = increment;
        message.angle_max = -pi + (scan_options_.bins - 1) * increment;
        message.range_min = scan_options_.range_min;
        message.range_max = scan_options_.range_max;
        message.time_increment = 0.0;
        message.scan_time = dt > 0.0 && dt <= max_local_gap_s_ ? dt : nominal_scan_time_s_;
        message.ranges = std::move(projected.ranges);
        tf_->sendTransform(transform_message(as_transform(projected.footprint_scan),
                                              "base_footprint", "scan_nav", stamp));
        scan_pub_->publish(message);
        scan_health_.accept(stamp);
        ++counts_.scan_output;
    }

    void process(Stamp stamp) {
        auto found = frames_.find(stamp);
        if (reset_required_ || found == frames_.end()) {
            return;
        }
        auto& frame = found->second;
        if (frame.odometry && frame.up && !frame.local_attempted) {
            if (!process_local(stamp, frame)) {
                return;
            }
        }
        if (!frame.odom_footprint) {
            return;
        }
        if (frame.localization && !frame.global_attempted) {
            process_global(stamp, frame);
        }
        if (frame.cloud && frame.lidar_in_imu && !frame.scan_attempted) {
            process_scan(stamp, frame);
        }
    }

    void publish_status() {
        const auto now = SteadyClock::now();
        const auto clock = get_clock();
        const auto clock_now = clock->now();
        // During replay, recent arrival is insufficient when the pipeline is
        // still draining measurements that are old on the recording timeline.
        const Stamp latest_stamp = clock->ros_time_is_active()
            ? std::max(last_received_odom_, clock_now.nanoseconds()) : last_received_odom_;
        const bool local_ready = local_tracking(now) && local_health_.fresh(now, local_timeout_s_, latest_stamp);
        const bool global_ready = map_tracking(now) && global_health_.fresh(now, global_timeout_s_, latest_stamp);
        const bool scan_ready = local_tracking(now) && scan_health_.fresh(now, scan_timeout_s_, latest_stamp);
        const bool replay_ready = !reset_required_ && local_ready && global_ready && scan_ready && velocity_result_.ready;
        const bool navigation_ready = replay_ready && body_calibration_verified_;
        std::string reason = "OK";
        if (reset_required_) {
            reason = reset_reason_;
            if (recovery_enabled_ && now >= next_restart_ && restart_lio_->service_is_ready()) {
                restart_lio_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
                next_restart_ = now + std::chrono::seconds(1);
            }
        } else if (!local_tracking(now)) {
            reason = lio_state_ ? lio_state_->reason : "WAIT_LIO";
        } else if (!local_ready) {
            reason = local_health_.valid ? "STALE_LOCAL_ODOMETRY" : local_health_.reason;
        } else if (!velocity_result_.ready) {
            reason = velocity_result_.reason;
        } else if (!global_ready) {
            reason = !map_tracking(now) ? "WAIT_MAP_TRACKING" :
                global_health_.valid ? "STALE_GLOBAL_LOCALIZATION" : "GLOBAL_" + global_health_.reason;
        } else if (!scan_ready) {
            reason = scan_health_.valid ? "STALE_SCAN" : "SCAN_" + scan_health_.reason;
        } else if (!body_calibration_verified_) {
            reason = "PROVISIONAL_BODY_CALIBRATION";
        }
        diagnostic_msgs::msg::DiagnosticStatus status;
        status.name = "nav_adapter";
        status.hardware_id = "go2";
        status.level = navigation_ready ? diagnostic_msgs::msg::DiagnosticStatus::OK :
            (reset_required_ ? diagnostic_msgs::msg::DiagnosticStatus::ERROR : diagnostic_msgs::msg::DiagnosticStatus::WARN);
        status.message = reason;
        auto add = [&status](const std::string& key, const std::string& value) {
            diagnostic_msgs::msg::KeyValue item;
            item.key = key;
            item.value = value;
            status.values.push_back(std::move(item));
        };
        auto flag = [&add](const std::string& key, bool value) { add(key, value ? "true" : "false"); };
        auto number = [&add](const std::string& key, auto value) { add(key, std::to_string(value)); };
        auto stream = [&add, &number, &now](const std::string& name, const StreamHealth& health) {
            number(name + "_stamp_ns", health.stamp);
            number(name + "_age_s", health.age(now));
            add(name + "_reason", health.reason);
        };
        flag("ready_for_replay", replay_ready);
        flag("navigation_ready", navigation_ready);
        flag("body_calibration_verified", body_calibration_verified_);
        flag("local_ready", local_ready);
        flag("global_ready", global_ready);
        flag("scan_ready", scan_ready);
        flag("velocity_ready", velocity_result_.ready && local_ready);
        flag("reset_required", reset_required_);
        flag("gravity_frozen", odom_camera_init_.has_value());
        add("velocity_reason", velocity_result_.reason);
        add("map_version", alignment_.map_version);
        if (recovery_enabled_ && lio_state_) {
            add("lio_session", lio_state_->session_id);
            number("lio_epoch", lio_state_->epoch);
        }
        if (recovery_enabled_ && prior_state_) {
            add("map_tracking_instance", prior_state_->instance_id);
            number("map_tracking_generation", prior_state_->generation);
        }
        stream("local", local_health_);
        stream("global", global_health_);
        stream("scan", scan_health_);
        number("gravity_drift_deg", gravity_drift_deg_);
        number("global_tilt_deg", projection_.tilt_deg);
        number("global_projection_error_m", projection_.max_xy_error_m);
        number("scan_processing_ms", scan_processing_ms_);
        flag("ground_valid", last_ground_.has_value());
        if (last_ground_) {
            number("ground_z_odom_m", last_ground_->z_m);
            number("ground_slope_deg", last_ground_->slope_deg);
            number("ground_support", last_ground_->support);
        }
        number("finite_points", finite_points_);
        number("self_points", self_points_);
        number("observed_bins", observed_bins_);
        number("obstacle_bins", obstacle_bins_);
        number("pending_frames", frames_.size());
        number("odom_received", counts_.odometry);
        number("gravity_received", counts_.gravity);
        number("extrinsic_received", counts_.extrinsic);
        number("cloud_received", counts_.cloud);
        number("localization_received", counts_.localization);
        number("odom_published", counts_.odom_output);
        number("scan_published", counts_.scan_output);
        number("global_published", counts_.global_output);
        number("duplicate_odometry", counts_.duplicate_odom);
        number("repeated_or_old_localization", counts_.duplicate_global);
        number("old_messages", counts_.old_messages);
        number("invalid_messages", counts_.invalid);
        number("unmatched_cloud", counts_.unmatched_cloud);
        number("unmatched_global", counts_.unmatched_global);
        number("unmatched_odom", counts_.unmatched_odom);
        number("invalid_scans", counts_.invalid_scans);
        number("invalid_velocity", counts_.invalid_velocity);
        diagnostic_msgs::msg::DiagnosticArray array;
        array.header.stamp = clock_now;
        array.status.push_back(std::move(status));
        status_pub_->publish(array);
    }

    VelocityEstimator velocity_;
    MapAlignment alignment_;
    Transform imu_body_ = Transform::Identity();
    bool body_calibration_verified_ = false;
    bool recovery_enabled_ = false;
    std::optional<LioTracking> lio_state_;
    std::optional<PriorTracking> prior_state_;
    std::unordered_set<std::string> retired_lio_, retired_prior_;
    SteadyClock::time_point lio_received_{}, prior_received_{}, next_restart_{};
    rclcpp::Subscription<LioTracking>::SharedPtr lio_tracking_sub_;
    rclcpp::Subscription<PriorTracking>::SharedPtr prior_tracking_sub_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr restart_lio_;
    ScanOptions scan_options_;
    double initial_imu_height_m_, max_gravity_drift_deg_, max_pose_jump_m_, max_pose_jump_rad_;
    double max_local_gap_s_, local_timeout_s_, scan_timeout_s_, global_timeout_s_, cache_duration_s_;
    double max_global_tilt_deg_, max_projection_error_m_, projection_radius_m_, projection_height_m_;
    double nominal_scan_time_s_;
    std::size_t cache_size_;
    std::map<Stamp, Frame> frames_;
    std::optional<Transform> odom_camera_init_;
    Eigen::Vector3d frozen_up_ = Eigen::Vector3d::Zero();
    std::optional<PlanarPose> previous_local_pose_;
    Stamp last_received_odom_ = 0, last_scan_attempt_ = 0;
    StreamHealth local_health_, global_health_, scan_health_;
    VelocityResult velocity_result_;
    ProjectionResidual projection_;
    Counts counts_;
    bool reset_required_ = false;
    std::string reset_reason_;
    double gravity_drift_deg_ = 0.0, scan_processing_ms_ = 0.0;
    std::optional<GroundEstimate> last_ground_;
    std::size_t finite_points_ = 0, self_points_ = 0, observed_bins_ = 0, obstacle_bins_ = 0;

    rclcpp::Publisher<Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<Scan>::SharedPtr scan_pub_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_;
    rclcpp::Subscription<Odometry>::SharedPtr odom_sub_, localization_sub_;
    rclcpp::Subscription<StampedGravity>::SharedPtr gravity_sub_;
    rclcpp::Subscription<StampedTransform>::SharedPtr extrinsic_sub_;
    rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
    rclcpp::TimerBase::SharedPtr status_timer_;
};
}  // namespace go2_navigation

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<go2_navigation::NavAdapter>());
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("nav_adapter"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
