#include "localization_node.hpp"
#include "global_localization.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <unistd.h>
#include <pcl/common/point_tests.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/wait_for_message.hpp>
#include <tf2_eigen/tf2_eigen.h>

namespace fs = std::filesystem;

namespace {
constexpr std::size_t frame_queue_size    = 20;
constexpr std::size_t odometry_queue_size = 200;

float read_float32(const std::uint8_t* data, bool swap_bytes) {
    float value;
    if (swap_bytes) {
        std::reverse_copy(data, data + sizeof(value), reinterpret_cast<unsigned char*>(&value));
    } else {
        std::memcpy(&value, data, sizeof(value));
    }
    return value;
}

std::optional<PointCloud> read_scan_xyz(const PointCloudROS2Type& msg) {
    const auto row_bytes  = std::uint64_t{msg.width} * msg.point_step;
    const auto data_bytes = std::uint64_t{msg.row_step} * msg.height;
    if (msg.width == 0 || msg.height == 0 || msg.point_step < sizeof(float) || msg.row_step < row_bytes ||
        msg.data.size() < data_bytes) {
        return std::nullopt;
    }

    constexpr std::array<const char*, 3> axes{"x", "y", "z"};
    std::array<std::size_t, axes.size()> offsets{};
    for (std::size_t i = 0; i < axes.size(); ++i) {
        const auto field = std::find_if(
            msg.fields.begin(), msg.fields.end(), [axis = axes[i]](const auto& field) { return field.name == axis; });
        if (field == msg.fields.end() || field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
            field->count != 1 || field->offset > msg.point_step - sizeof(float)) {
            return std::nullopt;
        }
        offsets[i] = field->offset;
    }

    const std::uint16_t marker          = 1;
    const bool          host_big_endian = *reinterpret_cast<const unsigned char*>(&marker) == 0;
    const bool          swap_bytes      = msg.is_bigendian != host_big_endian;
    PointCloud          scan;
    scan.reserve(static_cast<std::size_t>(msg.width) * msg.height);
    for (std::size_t row = 0; row < msg.height; ++row) {
        const auto* point_data = msg.data.data() + row * msg.row_step;
        for (std::size_t column = 0; column < msg.width; ++column, point_data += msg.point_step) {
            const Point point(read_float32(point_data + offsets[0], swap_bytes),
                              read_float32(point_data + offsets[1], swap_bytes),
                              read_float32(point_data + offsets[2], swap_bytes));
            if (pcl::isFinite(point)) {
                scan.push_back(point);
            }
        }
    }
    return scan;
}
}  // namespace

LocalizationNode::LocalizationNode() : Node("prior_map_localization_node") {}

bool LocalizationNode::initialize() {
    auto odometry_topic     = declare_parameter<std::string>("odometry_topic", "");
    auto pointcloud_topic   = declare_parameter<std::string>("pointcloud_topic", "");
    auto initial_pose_topic = declare_parameter<std::string>("initial_pose_topic", "/initialpose");
    auto prior_map_path     = declare_parameter<std::string>("prior_map_path", "");
    map_frame_              = declare_parameter<std::string>("map_frame", "map");
    recovery_enabled_       = declare_parameter<bool>("tracking_recovery", false);
    correction_timeout_s_   = declare_parameter<double>("tracking.correction_timeout_s", 6.0);
    if (!std::isfinite(correction_timeout_s_) || correction_timeout_s_ <= 0.0) {
        throw std::invalid_argument("tracking.correction_timeout_s must be finite and positive");
    }

    // 等待初始位姿和读取地图期间，由订阅队列保留里程计样本。
    auto odometry_sub = create_subscription<OdomType>(
        odometry_topic, odometry_queue_size, [this](OdomType::ConstSharedPtr msg) { on_odometry(std::move(msg)); });

    if (!recovery_enabled_) {
        RCLCPP_INFO(get_logger(), "等待话题 '%s' 上的有效初始位姿", initial_pose_topic.c_str());
        const auto node = shared_from_this();
        PoseType initial_pose_msg;
        while (rclcpp::ok() && !initial_pose_) {
            if (rclcpp::wait_for_message(initial_pose_msg, node, initial_pose_topic)) {
                cache_initial_pose(initial_pose_msg);
            }
        }
        if (!rclcpp::ok()) {
            return false;
        }

        if (rclcpp::Time(initial_pose_->header.stamp).nanoseconds() != 0) {
            // 保留初始位姿时刻之前的里程计。
            OdomType odometry;
            rclcpp::MessageInfo info;
            for (std::size_t i = 0; i < odometry_queue_size && odom_frame_.empty() && odometry_sub->take(odometry, info);
                 ++i) {
                on_odometry(std::make_shared<OdomType>(std::move(odometry)));
            }
        }
    }

    // PROJECT_ROOT_DIR 定义在 CMakelists.txt 中
    const fs::path project_root = PROJECT_ROOT_DIR;
    prior_map_path              = (project_root.parent_path().parent_path() / prior_map_path).string();
    prior_map_                  = pcl::make_shared<PointCloud>();
    if (pcl::io::loadPCDFile<Point>(prior_map_path, *prior_map_) < 0 || prior_map_->empty()) {
        RCLCPP_ERROR_STREAM(get_logger(), "无法读取有效的先验地图 " << prior_map_path);
        return false;
    }
    RCLCPP_INFO_STREAM(get_logger(), "读取先验地图 " << prior_map_path << " 成功");

    odometry_sub_         = std::move(odometry_sub);
    cloud_registered_sub_ = create_subscription<PointCloudROS2Type>(
        pointcloud_topic, frame_queue_size, [this](PointCloudROS2Type::ConstSharedPtr msg) {
            const rclcpp::Time stamp(msg->header.stamp);
            if (recovery_enabled_ && !valid_generation_stamp(stamp.nanoseconds())) {
                return;
            }
            const auto frame    = pending_frames_.try_emplace(stamp).first;
            frame->second.cloud = std::move(msg);
            process_frame_if_ready(frame);
        });
    localization_pub_     = create_publisher<OdomType>("/localization", 1);
    map_odom_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    publish_timer_        = create_wall_timer(std::chrono::milliseconds(20), [this] { publish_localization(); });

    registration_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    localization_timer_ = rclcpp::create_timer(
        this, get_clock(), std::chrono::seconds(2), [this] { run_global_localization(); }, registration_group_);

    if (recovery_enabled_) {
        instance_id_ = std::to_string(std::chrono::system_clock::now().time_since_epoch().count())
            + "-" + std::to_string(getpid());
        const auto qos = rclcpp::QoS(1).reliable().transient_local();
        tracking_pub_ = create_publisher<Tracking>("/prior_map_localization/tracking_status", qos);
        tracking_sub_ = create_subscription<LioTracking>(
            "/fast_lio/tracking_status", qos, [this](LioTracking::ConstSharedPtr msg) { on_lio_status(*msg); });
        reinitialize_service_ = create_service<Reinitialize>("/prior_map_localization/reinitialize",
            [this](const Reinitialize::Request::SharedPtr request, Reinitialize::Response::SharedPtr response) {
                reinitialize(*request, *response);
            });
        tracking_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] { tick_tracking_status(); });
        publish_tracking_status();
    }
    RCLCPP_INFO(get_logger(), "prior_map_localization_node初始化完成");
    return true;
}

void LocalizationNode::on_odometry(OdomType::ConstSharedPtr msg) {
    const auto& odom_frame = msg->header.frame_id;
    const auto& body_frame = msg->child_frame_id;
    if (odom_frame.empty() || body_frame.empty() || odom_frame == body_frame || odom_frame == map_frame_ ||
        body_frame == map_frame_ || !matches_odometry_frames(*msg)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "忽略坐标系无效或发生变化的里程计");
        return;
    }

    OdometrySample sample;
    tf2::fromMsg(msg->pose.pose, sample.T_odom_body);
    if (!sample.T_odom_body.matrix().allFinite()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "忽略位姿含非有限值的里程计");
        return;
    }
    const rclcpp::Time stamp(msg->header.stamp);
    if (recovery_enabled_ && (!valid_generation_stamp(stamp.nanoseconds()) ||
        (latest_odometry_ && stamp <= rclcpp::Time(latest_odometry_->message->header.stamp)))) {
        return;
    }
    sample.message = std::move(msg);
    if (recovery_enabled_) {
        seed_odometry_.emplace(stamp.nanoseconds(), sample);
        while (seed_odometry_.size() > odometry_queue_size) {
            seed_odometry_.erase(seed_odometry_.begin());
        }
    } else {
        cache_initial_odometry(sample);
    }
    if (!latest_odometry_ || stamp >= rclcpp::Time(latest_odometry_->message->header.stamp)) {
        latest_odometry_ = sample;
    }

    const auto frame       = pending_frames_.try_emplace(stamp).first;
    frame->second.odometry = std::move(sample);
    process_frame_if_ready(frame);
}

bool LocalizationNode::matches_odometry_frames(const OdomType& odometry) const {
    return odom_frame_.empty() || (odometry.header.frame_id == odom_frame_ && odometry.child_frame_id == body_frame_);
}

void LocalizationNode::process_frame_if_ready(PendingFrames::iterator frame) {
    if (!frame->second.odometry || !frame->second.cloud) {
        if (pending_frames_.size() > frame_queue_size) {
            pending_frames_.erase(pending_frames_.begin());
        }
        return;
    }

    const auto stamp       = frame->first;
    auto [odometry, cloud] = std::move(frame->second);
    pending_frames_.erase(frame);
    {
        const std::lock_guard lock(localization_mutex_);
        if (latest_frame_ && stamp <= latest_frame_->stamp) {
            return;
        }
    }
    const auto& odometry_msg = *odometry->message;
    if (cloud->header.frame_id != odometry_msg.header.frame_id || !matches_odometry_frames(odometry_msg)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "忽略点云与里程计坐标系不匹配的帧");
        return;
    }

    const auto scan_in_odom = read_scan_xyz(*cloud);
    if (!scan_in_odom || scan_in_odom->empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "点云缺少有效的 FLOAT32 XYZ 数据");
        return;
    }

    PointCloud scan_in_body;
    pcl::transformPointCloud(*scan_in_odom, scan_in_body, odometry->T_odom_body.inverse().matrix());
    scan_in_body.header.frame_id = odometry_msg.child_frame_id;
    scan_in_body.header.stamp    = static_cast<std::uint64_t>(stamp.nanoseconds() / 1000);  // PCL 使用微秒。

    if (odom_frame_.empty() && initial_pose_ && rclcpp::Time(initial_pose_->header.stamp).nanoseconds() == 0) {
        initialize_map_odom(odometry->T_odom_body, odometry_msg);
    }
    auto synchronized_frame = std::make_shared<const SynchronizedFrame>(
        SynchronizedFrame{stamp, std::move(*odometry), std::move(scan_in_body)});
    const std::lock_guard lock(localization_mutex_);
    latest_frame_ = std::move(synchronized_frame);
}

void LocalizationNode::cache_initial_odometry(const OdometrySample& sample) {
    if (!odom_frame_.empty() || !initial_pose_) {
        return;
    }
    const rclcpp::Time initial_stamp(initial_pose_->header.stamp);
    if (initial_stamp.nanoseconds() == 0) {
        return;
    }

    const auto&        odometry = *sample.message;
    const rclcpp::Time stamp(odometry.header.stamp);
    if (stamp == initial_stamp) {
        initialize_map_odom(sample.T_odom_body, odometry);
        return;
    }

    auto& closest = stamp < initial_stamp ? initial_odom_before_ : initial_odom_after_;
    if (closest && std::abs((stamp - initial_stamp).nanoseconds()) >=
                       std::abs((rclcpp::Time(closest->message->header.stamp) - initial_stamp).nanoseconds())) {
        return;
    }
    closest = sample;
    if (!initial_odom_before_ || !initial_odom_after_) {
        return;
    }

    const auto& before_msg = *initial_odom_before_->message;
    const auto& after_msg  = *initial_odom_after_->message;
    if (before_msg.header.frame_id != after_msg.header.frame_id ||
        before_msg.child_frame_id != after_msg.child_frame_id) {
        return;
    }

    const rclcpp::Time before_stamp(before_msg.header.stamp);
    const rclcpp::Time after_stamp(after_msg.header.stamp);
    const double       ratio = (initial_stamp - before_stamp).seconds() / (after_stamp - before_stamp).seconds();

    const auto&              before = initial_odom_before_->T_odom_body;
    const auto&              after  = initial_odom_after_->T_odom_body;
    const Eigen::Quaterniond before_rotation(before.linear());
    const Eigen::Quaterniond after_rotation(after.linear());
    Eigen::Isometry3d        T_odom_body = Eigen::Isometry3d::Identity();
    T_odom_body.linear()                 = before_rotation.slerp(ratio, after_rotation).toRotationMatrix();
    T_odom_body.translation()            = (1.0 - ratio) * before.translation() + ratio * after.translation();
    initialize_map_odom(T_odom_body, odometry);
}

void LocalizationNode::initialize_map_odom(const Eigen::Isometry3d& T_odom_body_at_init, const OdomType& odometry) {
    Eigen::Isometry3d T_map_body_initial;
    tf2::fromMsg(initial_pose_->pose.pose, T_map_body_initial);
    odom_frame_ = odometry.header.frame_id;
    body_frame_ = odometry.child_frame_id;
    if (latest_odometry_ && !matches_odometry_frames(*latest_odometry_->message)) {
        latest_odometry_.reset();
    }
    {
        const std::lock_guard lock(localization_mutex_);
        if (latest_frame_ && !matches_odometry_frames(*latest_frame_->odometry.message)) {
            latest_frame_.reset();
        }
        T_map_odom_ = T_map_body_initial * T_odom_body_at_init.inverse();
    }
    initial_odom_before_.reset();
    initial_odom_after_.reset();
    RCLCPP_INFO(get_logger(), "已建立 T_map_odom 初值");
}

void LocalizationNode::run_global_localization() {
    std::shared_ptr<const SynchronizedFrame> frame;
    std::optional<Eigen::Isometry3d>         T_map_odom;
    std::uint64_t generation;
    {
        const std::lock_guard lock(localization_mutex_);
        frame      = latest_frame_;
        T_map_odom = T_map_odom_;
        generation = generation_;
    }
    if (!frame || (last_processed_frame_stamp_ && frame->stamp == *last_processed_frame_stamp_)) {
        return;
    }
    if (!T_map_odom) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "等待初始位姿对应时刻的里程计");
        return;
    }

    // 当前 FAST-LIO 使用 MID360 的全周扫描。
    const double     fov_rad    = 2.0 * std::acos(-1.0);
    constexpr double fov_far    = 150.0;
    last_processed_frame_stamp_ = frame->stamp;
    RegistrationAtScaleResult quality;
    const bool corrected = try_update_map_odom_transform(
        *prior_map_, frame->scan_in_body, frame->odometry.T_odom_body, fov_rad, fov_far, *T_map_odom, &quality);
    {
        const std::lock_guard lock(localization_mutex_);
        if (generation != generation_ || !T_map_odom_) {
            return;
        }
        fitness_ = quality.fitness;
        rmse_m_ = std::isfinite(quality.inlier_rmse) ? quality.inlier_rmse : -1.0;
        if (!corrected) {
            ++correction_failures_;
            return;
        }
        if (recovery_enabled_) {
            const auto current = *T_map_odom_ * frame->odometry.T_odom_body;
            const auto proposed = *T_map_odom * frame->odometry.T_odom_body;
            if ((proposed.translation() - current.translation()).norm() > 0.75 ||
                Eigen::Quaterniond(current.linear()).angularDistance(Eigen::Quaterniond(proposed.linear())) > 0.25) {
                // Disallow publication as soon as the registration thread detects the jump.
                T_map_odom_.reset();
                correction_fault_ = "GLOBAL_CORRECTION_JUMP";
                return;
            }
        }
        T_map_odom_ = *T_map_odom;
        last_correction_ns_ = frame->stamp.nanoseconds();
        correction_received_ = Steady::now();
        correction_failures_ = 0;
    }
    RCLCPP_INFO(get_logger(), "全局定位纠正成功，扫描时标 %.9f", frame->stamp.seconds());
}

void LocalizationNode::publish_localization() {
    if (!latest_odometry_ || (recovery_enabled_ && !lio_is_healthy())) {
        return;
    }
    const auto& odometry = *latest_odometry_->message;
    // 同一里程计时标重复发送同一个位姿。异步地图纠正随下一条新里程计生效。
    if (last_localization_ && last_localization_->header.stamp == odometry.header.stamp) {
        if (!recovery_enabled_) {
            localization_pub_->publish(*last_localization_);
        }
        return;
    }
    std::optional<Eigen::Isometry3d> T_map_odom;
    {
        const std::lock_guard lock(localization_mutex_);
        T_map_odom = T_map_odom_;
    }
    if (!T_map_odom) {
        return;
    }

    const Eigen::Isometry3d T_map_body = *T_map_odom * latest_odometry_->T_odom_body;
    OdomType                localization;
    localization.header.stamp    = odometry.header.stamp;
    localization.header.frame_id = map_frame_;
    localization.child_frame_id  = body_frame_;
    localization.pose.pose       = tf2::toMsg(T_map_body);
    localization.twist           = odometry.twist;

    // 与 FAST-LIO 的 odom 到 body TF 使用同一时标，支持按里程计时刻查询整条坐标链。
    auto map_odom_tf           = tf2::eigenToTransform(*T_map_odom);
    map_odom_tf.header         = localization.header;
    map_odom_tf.child_frame_id = odom_frame_;
    map_odom_broadcaster_->sendTransform(map_odom_tf);
    localization_pub_->publish(localization);
    last_localization_ = std::move(localization);
}

bool LocalizationNode::lio_is_healthy() const {
    return lio_status_ && lio_status_->state == LioTracking::TRACKING && lio_status_->first_valid_ns > 0 &&
        Steady::now() - lio_received_ < std::chrono::milliseconds(750);
}

bool LocalizationNode::valid_generation_stamp(std::int64_t stamp) const {
    return stamp > 0 && lio_is_healthy() && stamp >= first_seed_ns_;
}

void LocalizationNode::reset_localization(std::string reason, std::int64_t floor_ns) {
    {
        const std::lock_guard lock(localization_mutex_);
        ++generation_;
        T_map_odom_.reset();
        latest_frame_.reset();
        last_correction_ns_ = 0;
        correction_fault_.clear();
        correction_failures_ = 0;
        fitness_ = 0.0;
        rmse_m_ = -1.0;
    }
    first_seed_ns_ = floor_ns;
    seed_odometry_.clear();
    pending_frames_.clear();
    latest_odometry_.reset();
    last_localization_.reset();
    accepted_seed_.reset();
    odom_frame_.clear();
    body_frame_.clear();
    recovery_reason_ = std::move(reason);
    RCLCPP_WARN(get_logger(), "Global localization invalidated generation=%lu reason=%s",
                static_cast<unsigned long>(generation_), recovery_reason_.c_str());
}

void LocalizationNode::on_lio_status(const LioTracking& status) {
    if (status.session_id.empty() || retired_lio_sessions_.count(status.session_id) ||
        (lio_status_ && status.session_id == lio_status_->session_id && status.sequence <= lio_status_->sequence)) {
        return;
    }
    const bool different = !lio_status_ || status.session_id != lio_status_->session_id ||
        status.epoch != lio_status_->epoch;
    if (lio_status_ && status.session_id != lio_status_->session_id) {
        retired_lio_sessions_.insert(lio_status_->session_id);
    }
    lio_status_ = status;
    lio_received_ = Steady::now();
    const bool healthy = lio_is_healthy();
    if (different || (!healthy && lio_was_healthy_)) {
        reset_localization(healthy ? "WAIT_SEED" : status.reason, status.first_valid_ns);
    }
    if (healthy && !lio_was_healthy_) {
        first_seed_ns_ = std::max(first_seed_ns_, status.first_valid_ns);
        recovery_reason_ = "WAIT_SEED";
    }
    if (different || healthy != lio_was_healthy_) {
        publish_tracking_status();
    }
    lio_was_healthy_ = healthy;
}

void LocalizationNode::tick_tracking_status() {
    if (!lio_is_healthy() && lio_was_healthy_) {
        lio_was_healthy_ = false;
        reset_localization("LIO_HEARTBEAT_TIMEOUT", first_seed_ns_);
    } else if (lio_is_healthy()) {
        const auto latest = latest_odometry_ ? rclcpp::Time(latest_odometry_->message->header.stamp).nanoseconds() : 0;
        std::string fault;
        {
            const std::lock_guard lock(localization_mutex_);
            fault = correction_fault_;
            if (T_map_odom_ && (Steady::now() - correction_received_ > std::chrono::duration<double>(correction_timeout_s_)
                || (latest - last_correction_ns_) * 1e-9 > correction_timeout_s_)) {
                fault = "GLOBAL_CORRECTION_TIMEOUT";
            }
        }
        if (!fault.empty()) {
            reset_localization(std::move(fault), std::max(first_seed_ns_, latest + 1));
        }
    }
    publish_tracking_status();
}

void LocalizationNode::publish_tracking_status() {
    Tracking status;
    if (lio_status_) {
        status.session_id = lio_status_->session_id;
        status.epoch = lio_status_->epoch;
    }
    status.instance_id = instance_id_;
    status.sequence = ++status_sequence_;
    status.first_valid_ns = first_seed_ns_;
    status.latest_pose_ns = last_localization_ ? rclcpp::Time(last_localization_->header.stamp).nanoseconds() : 0;
    status.request_id = accepted_seed_ ? accepted_seed_->request_id : 0;
    {
        const std::lock_guard lock(localization_mutex_);
        status.generation = generation_;
        status.state = !lio_is_healthy() ? Tracking::WAIT_LIO :
            T_map_odom_ ? Tracking::TRACKING : Tracking::WAIT_SEED;
        status.reason = correction_fault_.empty() ? recovery_reason_ : correction_fault_;
        status.last_correction_ns = last_correction_ns_;
        status.fitness = fitness_;
        status.rmse_m = rmse_m_;
        status.consecutive_failures = correction_failures_;
    }
    tracking_pub_->publish(status);
}

void LocalizationNode::reinitialize(const Reinitialize::Request& request, Reinitialize::Response& response) {
    response.session_id = request.session_id;
    response.epoch = request.epoch;
    response.instance_id = request.instance_id;
    response.generation = request.generation;
    response.request_id = request.request_id;
    response.reason = "WRONG_GENERATION";
    if (!lio_is_healthy() || request.session_id != lio_status_->session_id || request.epoch != lio_status_->epoch ||
        request.instance_id != instance_id_ || request.generation != generation_ || !request.request_id) {
        return;
    }
    if (accepted_seed_) {
        response.duplicate = *accepted_seed_ == request;
        response.accepted = response.duplicate;
        response.reason = response.duplicate ? "ALREADY_APPLIED" : "GENERATION_ALREADY_SEEDED";
        if (response.accepted) {
            response.applied_ns = rclcpp::Time(accepted_seed_->seed.header.stamp).nanoseconds();
        }
        return;
    }
    response.reason = "INVALID_SEED";
    if (!std::isfinite(request.fitness) || request.fitness < 0.8 || request.fitness > 1.0 ||
        !std::isfinite(request.rmse_m) || request.rmse_m < 0.0 || request.rmse_m > 0.25) {
        return;
    }
    cache_initial_pose(request.seed);
    auto seed = std::exchange(initial_pose_, std::nullopt);
    if (!seed) {
        return;
    }
    const auto stamp = rclcpp::Time(seed->header.stamp).nanoseconds();
    response.reason = "STALE_SEED";
    if (!valid_generation_stamp(stamp) ||
        (!seed_odometry_.empty() && seed_odometry_.rbegin()->first - stamp > 2000000000LL) ||
        (get_clock()->ros_time_is_active() && get_clock()->now().nanoseconds() - stamp > 2500000000LL)) {
        return;
    }

    const auto after = seed_odometry_.lower_bound(stamp);
    response.reason = "ODOMETRY_NOT_BRACKETED";
    if (after == seed_odometry_.end()) {
        return;
    }
    Eigen::Isometry3d local_pose = after->second.T_odom_body;
    const auto &odometry = *after->second.message;
    if (after->first != stamp) {
        if (after == seed_odometry_.begin()) {
            return;
        }
        const auto before = std::prev(after);
        const auto interval = after->first - before->first;
        if (interval > 200000000 || before->second.message->header.frame_id != odometry.header.frame_id ||
            before->second.message->child_frame_id != odometry.child_frame_id) {
            return;
        }
        const double ratio = static_cast<double>(stamp - before->first) / interval;
        const auto &a = before->second.T_odom_body;
        local_pose.linear() = Eigen::Quaterniond(a.linear()).slerp(ratio, Eigen::Quaterniond(local_pose.linear()))
            .toRotationMatrix();
        local_pose.translation() = ((1.0 - ratio) * a.translation() + ratio * local_pose.translation()).eval();
    }
    odom_frame_ = odometry.header.frame_id;
    body_frame_ = odometry.child_frame_id;
    Eigen::Isometry3d global_pose;
    tf2::fromMsg(seed->pose.pose, global_pose);
    {
        const std::lock_guard lock(localization_mutex_);
        T_map_odom_ = global_pose * local_pose.inverse();
        last_correction_ns_ = stamp;
        correction_received_ = Steady::now();
        fitness_ = request.fitness;
        rmse_m_ = request.rmse_m;
    }
    accepted_seed_ = request;
    recovery_reason_ = "SEEDED";
    response.accepted = true;
    response.reason = "APPLIED";
    response.applied_ns = stamp;
    RCLCPP_INFO(get_logger(), "Applied global seed epoch=%lu generation=%lu request=%lu stamp_ns=%ld",
                static_cast<unsigned long>(request.epoch), static_cast<unsigned long>(generation_),
                static_cast<unsigned long>(request.request_id), static_cast<long>(stamp));
    publish_tracking_status();
}

void LocalizationNode::cache_initial_pose(const PoseType& msg) {
    if (msg.header.frame_id != map_frame_) {
        RCLCPP_WARN(get_logger(),
                    "忽略坐标系为 '%s' 的初始位姿，期望地图坐标系 '%s'",
                    msg.header.frame_id.c_str(),
                    map_frame_.c_str());
        return;
    }
    if (msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000U) {
        RCLCPP_WARN(get_logger(), "忽略时间戳无效的初始位姿");
        return;
    }

    const auto& position = msg.pose.pose.position;
    if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z)) {
        RCLCPP_WARN(get_logger(), "忽略位置含非有限值的初始位姿");
        return;
    }

    const auto&  orientation = msg.pose.pose.orientation;
    const double quaternion_norm =
        std::hypot(std::hypot(orientation.x, orientation.y), std::hypot(orientation.z, orientation.w));
    constexpr double min_quaternion_norm = 1e-9;
    if (!std::isfinite(quaternion_norm) || quaternion_norm < min_quaternion_norm) {
        RCLCPP_WARN(get_logger(), "忽略四元数无效的初始位姿");
        return;
    }

    initial_pose_    = msg;
    auto& normalized = initial_pose_->pose.pose.orientation;
    normalized.x /= quaternion_norm;
    normalized.y /= quaternion_norm;
    normalized.z /= quaternion_norm;
    normalized.w /= quaternion_norm;

    RCLCPP_INFO(get_logger(),
                "已缓存初始位姿，帧 %s，时标 %d.%09u，位置 (%.3f, %.3f, %.3f)，四元数 (%.6f, %.6f, %.6f, %.6f)",
                msg.header.frame_id.c_str(),
                msg.header.stamp.sec,
                msg.header.stamp.nanosec,
                position.x,
                position.y,
                position.z,
                normalized.x,
                normalized.y,
                normalized.z,
                normalized.w);
}
