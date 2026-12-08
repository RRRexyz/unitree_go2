#pragma once

#include <rclcpp/rclcpp.hpp>
#include "common.hpp"
#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <tf2_ros/transform_broadcaster.h>

class LocalizationNode : public rclcpp::Node {
public:
    LocalizationNode();
    bool initialize();

private:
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

    PendingFrames                                       pending_frames_;
    std::optional<OdometrySample>                       latest_odometry_;
    std::optional<geometry_msgs::msg::TransformStamped> last_map_odom_tf_;

    // 订阅回调与配准回调共享同步帧和最近一次有效的地图校正。
    std::mutex                               localization_mutex_;
    std::shared_ptr<const SynchronizedFrame> latest_frame_;
    std::optional<Eigen::Isometry3d>         T_map_odom_;

    std::optional<rclcpp::Time>      last_processed_frame_stamp_;
    rclcpp::CallbackGroup::SharedPtr registration_group_;
    rclcpp::TimerBase::SharedPtr     localization_timer_;
    rclcpp::TimerBase::SharedPtr     publish_timer_;
};
