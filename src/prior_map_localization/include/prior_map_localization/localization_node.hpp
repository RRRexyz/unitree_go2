#pragma once

#include <rclcpp/rclcpp.hpp>
#include "common.hpp"
#include <Eigen/Geometry>
#include <chrono>
#include <fast_lio/msg/tracking_status.hpp>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_set>
#include <tf2_ros/transform_broadcaster.h>
#include <prior_map_localization/msg/tracking_status.hpp>
#include <prior_map_localization/srv/reinitialize.hpp>

class LocalizationNode : public rclcpp::Node {
public:
    LocalizationNode();
    bool initialize();

private:
    using LioTracking = fast_lio::msg::TrackingStatus;
    using Tracking = prior_map_localization::msg::TrackingStatus;
    using Reinitialize = prior_map_localization::srv::Reinitialize;
    using Steady = std::chrono::steady_clock;
    struct OdometrySample {
        OdomType::ConstSharedPtr message;
        Eigen::Isometry3d        T_odom_body;
    };
    struct PendingFrame {
        std::optional<OdometrySample>      odometry;
        PointCloudROS2Type::ConstSharedPtr cloud;
    };
    using PendingFrames = std::map<rclcpp::Time, PendingFrame>;

    struct SynchronizedFrame {
        rclcpp::Time   stamp;
        OdometrySample odometry;
        PointCloud     scan_in_body;
    };

    void cache_initial_pose(const PoseType& msg);
    void cache_initial_odometry(const OdometrySample& sample);
    void initialize_map_odom(const Eigen::Isometry3d& T_odom_body_at_init, const OdomType& odometry);
    bool matches_odometry_frames(const OdomType& odometry) const;
    void on_odometry(OdomType::ConstSharedPtr msg);
    void process_frame_if_ready(PendingFrames::iterator frame);
    void run_global_localization();
    void publish_localization();
    void on_lio_status(const LioTracking& status);
    bool lio_is_healthy() const;
    bool valid_generation_stamp(std::int64_t stamp) const;
    void reset_localization(std::string reason, std::int64_t floor_ns);
    void tick_tracking_status();
    void publish_tracking_status();
    void reinitialize(const Reinitialize::Request& request, Reinitialize::Response& response);

    rclcpp::Subscription<OdomType>::SharedPtr           odometry_sub_;
    rclcpp::Subscription<PointCloudROS2Type>::SharedPtr cloud_registered_sub_;
    rclcpp::Publisher<OdomType>::SharedPtr              localization_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster>      map_odom_broadcaster_;

    PointCloud::Ptr               prior_map_;
    std::string                   map_frame_;
    std::string                   odom_frame_;
    std::string                   body_frame_;
    std::optional<PoseType>       initial_pose_;
    std::optional<OdometrySample> initial_odom_before_;
    std::optional<OdometrySample> initial_odom_after_;

    PendingFrames                pending_frames_;
    std::optional<OdometrySample> latest_odometry_;
    std::optional<OdomType>       last_localization_;
    std::map<std::int64_t, OdometrySample> seed_odometry_;
    std::optional<Reinitialize::Request> accepted_seed_;
    std::optional<LioTracking> lio_status_;
    std::unordered_set<std::string> retired_lio_sessions_;
    Steady::time_point lio_received_{};
    std::int64_t first_seed_ns_ = 0;
    std::string recovery_reason_ = "WAIT_LIO";
    std::string instance_id_;
    std::uint64_t status_sequence_ = 0;
    bool recovery_enabled_ = false;
    bool lio_was_healthy_ = false;
    double correction_timeout_s_ = 6.0;
    rclcpp::Subscription<LioTracking>::SharedPtr tracking_sub_;
    rclcpp::Publisher<Tracking>::SharedPtr tracking_pub_;
    rclcpp::Service<Reinitialize>::SharedPtr reinitialize_service_;
    rclcpp::TimerBase::SharedPtr tracking_timer_;

    // 订阅回调与配准回调共享同步帧和最近一次有效的地图校正。
    std::mutex                               localization_mutex_;
    std::shared_ptr<const SynchronizedFrame> latest_frame_;
    std::optional<Eigen::Isometry3d>         T_map_odom_;
    std::uint64_t                           generation_ = 0;
    std::int64_t                            last_correction_ns_ = 0;
    Steady::time_point                       correction_received_{};
    std::string                              correction_fault_;
    double                                   fitness_ = 0.0, rmse_m_ = 0.0;
    std::uint32_t                            correction_failures_ = 0;

    std::optional<rclcpp::Time>      last_processed_frame_stamp_;
    rclcpp::CallbackGroup::SharedPtr registration_group_;
    rclcpp::TimerBase::SharedPtr     localization_timer_;
    rclcpp::TimerBase::SharedPtr     publish_timer_;
};
