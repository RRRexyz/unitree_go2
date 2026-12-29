#include "btc_relocalizer.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <fast_lio/msg/tracking_status.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <prior_map_localization/msg/tracking_status.hpp>
#include <prior_map_localization/srv/reinitialize.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace btc_relocalization {
namespace {
using Odom = nav_msgs::msg::Odometry;
using InitialPose = geometry_msgs::msg::PoseWithCovarianceStamped;
using Diagnostic = diagnostic_msgs::msg::DiagnosticStatus;
using DiagnosticArray = diagnostic_msgs::msg::DiagnosticArray;
using Endpoint = rclcpp::TopicEndpointInfo;
using Gid = std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>;

Gid publisher_gid(const rclcpp::MessageInfo &info) {
    Gid gid{};
    const auto &data = info.get_rmw_message_info().publisher_gid.data;
    std::copy(std::begin(data), std::end(data), gid.begin());
    return gid;
}

std::string full_name(const Endpoint &endpoint) {
    const auto &ns = endpoint.node_namespace();
    return (ns == "/" ? ns : ns + "/") + endpoint.node_name();
}

struct Settings {
    bool dry_run;
    bool tracking_recovery;
    std::string setting_path, btc_db_file, map_pcd_file;
    std::string cloud_topic, odometry_topic, initial_pose_topic, localization_topic;
    std::string prior_node, map_frame, odom_frame, body_frame;
    std::size_t sync_queue_size;
    WorkerOptions workers;
    ConsensusOptions consensus;
    Duration handoff_timeout;
    double position_variance, rotation_variance;
};

Settings declare_settings(rclcpp::Node &node) {
    const auto string = [&](const char *name, const std::string &fallback) {
        auto value = node.declare_parameter(name, fallback);
        if (value.empty()) {
            throw std::invalid_argument(std::string("必需参数为空 ") + name);
        }
        return value;
    };
    const auto integer = [&](const char *name, int fallback, int minimum) {
        const auto value = node.declare_parameter<std::int64_t>(name, fallback);
        if (value < minimum || value > std::numeric_limits<int>::max()) {
            throw std::invalid_argument(std::string("整数参数超出有效范围 ") + name);
        }
        return static_cast<int>(value);
    };
    const auto positive = [&](const char *name, double fallback) {
        const double value = node.declare_parameter(name, fallback);
        if (!std::isfinite(value) || value <= 0) {
            throw std::invalid_argument(std::string("参数必须为有限正数 ") + name);
        }
        return value;
    };
    const auto fraction = [&](const char *name, double fallback, bool allow_zero = true) {
        const double value = node.declare_parameter(name, fallback);
        if (!std::isfinite(value) || value < 0 || value > 1 || (!allow_zero && value == 0)) {
            throw std::invalid_argument(std::string("比例参数超出有效范围 ") + name);
        }
        return value;
    };
    const auto duration = [&](const char *name, double fallback, bool frequency = false) {
        const double value = positive(name, fallback);
        const double ns = (frequency ? 1.0 / value : value) * 1e9;
        if (ns < 1.0 || ns >= static_cast<double>(Duration::max().count()) / 2) {
            throw std::invalid_argument(std::string("时间参数超出有效范围 ") + name);
        }
        return Duration(static_cast<Duration::rep>(ns));
    };

    Settings cfg{};
    cfg.dry_run = node.declare_parameter("dry_run", true);
    cfg.tracking_recovery = node.declare_parameter("tracking_recovery", false);
    if (cfg.tracking_recovery && cfg.dry_run) {
        throw std::invalid_argument("tracking_recovery requires the versioned map handoff");
    }
    cfg.setting_path = string("setting_path", "");
    cfg.btc_db_file = string("btc_db_file", "");
    cfg.map_pcd_file = string("map_pcd_file", "");
    cfg.cloud_topic = string("cloud_topic", "/cloud_registered_body");
    cfg.odometry_topic = string("odometry_topic", "/Odometry");
    cfg.initial_pose_topic = string("initial_pose_topic", "/initialpose");
    cfg.localization_topic = string("localization_topic", "/localization");
    cfg.prior_node = string("prior_node", "/prior_map_localization_node");
    cfg.map_frame = string("map_frame", "map");
    cfg.odom_frame = string("odom_frame", "camera_init");
    cfg.body_frame = string("body_frame", "body");
    if (cfg.prior_node.front() != '/' || cfg.prior_node.back() == '/' ||
        cfg.map_frame == cfg.odom_frame || cfg.map_frame == cfg.body_frame || cfg.odom_frame == cfg.body_frame) {
        throw std::invalid_argument("prior_node 需要完整节点名，map_frame、odom_frame、body_frame 需要各自独立");
    }
    if (node.declare_parameter<std::int64_t>("skip_near_num", 0) != 0) {
        throw std::invalid_argument("在线跨序列查询要求 skip_near_num=0");
    }

    cfg.sync_queue_size = integer("sync_queue_size", 20, 1);
    cfg.workers.btc_period = duration("btc_rate_hz", 5.0, true);
    cfg.workers.icp_period = duration("icp_rate_hz", 1.0, true);
    cfg.workers.max_age = duration("max_result_age_s", 2.0);
    cfg.workers.min_btc_score = fraction("btc_min_score", 0.30);
    auto &icp = cfg.workers.icp;
    const int method = integer("method", 5, 4);
    if (method != 4 && method != 5) {
        throw std::invalid_argument("method 仅支持 4 (PPL) 和 5 (RPPL)");
    }
    icp.registration.method = method == 4 ? fast_robust_icp::Method::PPL : fast_robust_icp::Method::RPPL;
    icp.registration.max_icp = integer("max_icp", 50, 1);
    icp.registration.verbose = false;
    icp.registration.print_energy = false;
    icp.verbose = false;
    icp.voxel_leaf = positive("voxel_leaf", 0.30);
    icp.submap_radius = positive("submap_radius", 20.0);
    icp.submap_z_half = positive("submap_z_half", 20.0);
    icp.source_radius = positive("source_radius", 20.0);
    icp.normal_k = integer("normal_k", 10, 3);
    icp.eval_inlier_dist = positive("eval_inlier_dist", 0.30);
    icp.eval_trim_ratio = fraction("eval_trim_ratio", 0.70, false);
    icp.accept_fitness = fraction("accept_fitness", 0.80);
    icp.accept_rmse = positive("accept_rmse", 0.25);
    icp.max_shift_xy = icp.max_refine_shift_xy = positive("max_refine_shift_xy", 1.0);
    icp.max_shift_z = icp.max_refine_shift_z = positive("max_refine_shift_z", 1.0);
    icp.max_shift_yaw_deg = icp.max_refine_yaw_deg = positive("max_refine_yaw_deg", 3.0);
    if (icp.source_radius > icp.submap_radius) {
        throw std::invalid_argument("source_radius 必须小于或等于 submap_radius");
    }

    cfg.consensus.count = integer("consensus_count", 3, 2);
    cfg.consensus.window = duration("consensus_window_s", 5.0);
    cfg.consensus.translation_m = positive("consensus_translation_m", 0.30);
    cfg.consensus.rotation_deg = positive("consensus_rotation_deg", 3.0);
    if (static_cast<std::size_t>(cfg.consensus.window / std::max(cfg.workers.btc_period, cfg.workers.icp_period)) <
        cfg.consensus.count - 1) {
        throw std::invalid_argument("consensus_window_s 无法容纳指定频率下的 consensus_count");
    }
    const double pos = positive("initial_position_std_m", 0.30);
    const double rot = positive("initial_rotation_std_deg", 3.0) * (3.14159265358979323846 / 180.0);
    cfg.position_variance = pos * pos;
    cfg.rotation_variance = rot * rot;
    if (!std::isfinite(cfg.position_variance) || !std::isfinite(cfg.rotation_variance) ||
        cfg.position_variance <= 0 || cfg.rotation_variance <= 0) {
        throw std::invalid_argument("初值协方差超出有效范围");
    }
    cfg.handoff_timeout = duration("handoff_timeout_s", 10.0);
    return cfg;
}

std::string metric(std::optional<double> value) {
    if (!value || !std::isfinite(*value)) {
        return {};
    }
    std::ostringstream out;
    out << std::setprecision(9) << *value;
    return out.str();
}

std::string rss_kib() {
    std::ifstream status("/proc/self/status");
    std::string line;
    while (std::getline(status, line)) {
        if (line.rfind("VmRSS:", 0) == 0) {
            std::istringstream value(line.substr(6));
            std::string kb;
            value >> kb;
            return kb;
        }
    }
    return {};
}

void log_task(const rclcpp::Logger &logger, const TaskReport &report) {
    std::ostringstream out;
    out << "RELOC_TASK stage=" << (report.icp ? "icp" : "btc")
        << " epoch=" << report.capture.epoch << " seq=" << report.capture.seq
        << " stamp_ns=" << report.capture.stamp_ns << " cand_id=" << report.candidate_id
        << " btc_score=" << metric(report.btc_score)
        << " btc_ms=" << metric(report.btc_ms) << " icp_ms=" << metric(report.icp_ms)
        << " result_age_ms=" << metric(report.age_ms)
        << " reject=" << (report.rejection.empty() ? "NONE" : report.rejection);
    if (report.registration) {
        const auto &icp = *report.registration;
        out << " source=" << icp.source << " fitness=" << metric(icp.fitness) << " rmse_m=" << metric(icp.rmse)
            << " fitness_init=" << metric(icp.fitness_init) << " rmse_init=" << metric(icp.rmse_init)
            << " fitness_solved=" << metric(icp.fitness_solved) << " rmse_solved=" << metric(icp.rmse_solved)
            << " shift_m=" << metric(icp.source == "icp" ? std::optional<double>(icp.shift) : std::nullopt)
            << " shift_yaw_deg=" << metric(icp.source == "icp" ? std::optional<double>(icp.shift_yaw_deg) : std::nullopt)
            << " library_icp_ms=" << metric(icp.ms);
    }
    auto detail = report.detail;
    std::replace(detail.begin(), detail.end(), '\n', ' ');
    out << " note=" << std::quoted(detail);
    RCLCPP_INFO(logger, "%s", out.str().c_str());
}
}  // namespace

class RelocalizationNode : public rclcpp::Node {
public:
    RelocalizationNode()
        : Node("btc_relocalization_node"),
          settings_(declare_settings(*this)),
          sync_(settings_.sync_queue_size, settings_.odom_frame, settings_.body_frame),
          consensus_(settings_.consensus),
          handoff_(settings_.dry_run, settings_.handoff_timeout) {
        const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
        status_pub_ = create_publisher<DiagnosticArray>("~/status", qos);
        verified_pub_ = create_publisher<InitialPose>("~/verified_pose", qos);
        if (!settings_.dry_run && !settings_.tracking_recovery) {
            initial_pub_ = create_publisher<InitialPose>(settings_.initial_pose_topic, qos);
        }
        localization_sub_ = create_subscription<Odom>(
            settings_.localization_topic, rclcpp::QoS(settings_.sync_queue_size),
            [this](Odom::ConstSharedPtr msg, const rclcpp::MessageInfo &info) { on_localization(*msg, info); });
        emit_status();

        ConfigSetting config;
        try {
            load_config_setting(settings_.setting_path, config, true);
        } catch (const std::exception &error) {
            throw std::runtime_error("BTC 配置 " + settings_.setting_path + " " + error.what());
        }
        config.skip_near_num_ = 0;
        btc_ = std::make_unique<BtcDescManager>(config);
        if (!btc_->LoadBtcDatabase(settings_.btc_db_file, true)) {
            throw std::runtime_error("无法加载可查询的 BTC 数据库 " + settings_.btc_db_file);
        }
        icp_ = std::make_unique<fast_robust_icp::Relocalizer>(settings_.workers.icp);
        std::string error;
        if (!icp_->load_map(settings_.map_pcd_file, &error) || !icp_->map_ready() || icp_->map_point_count() == 0) {
            throw std::runtime_error("无法加载先验地图 " + settings_.map_pcd_file + " " + error);
        }
        RCLCPP_INFO(get_logger(), "已加载 BTC 配置 %s，库 %s（%zu 帧），地图 %s（降采样后 %zu 点）",
                    settings_.setting_path.c_str(), settings_.btc_db_file.c_str(), btc_->plane_cloud_vec_.size(),
                    settings_.map_pcd_file.c_str(), icp_->map_point_count());
        const auto &gate = settings_.workers.icp;
        RCLCPP_INFO(get_logger(),
                    "dry_run=%s method=%d btc_score>=%.3f fitness>=%.3f rmse<=%.3f "
                    "refine_xy<=%.2f refine_z<=%.2f refine_yaw<=%.2f consensus=%zu/%.1fs/%.2fm/%.2fdeg",
                    settings_.dry_run ? "true" : "false", static_cast<int>(gate.registration.method),
                    settings_.workers.min_btc_score, gate.accept_fitness, gate.accept_rmse, gate.max_refine_shift_xy,
                    gate.max_refine_shift_z, gate.max_refine_yaw_deg, settings_.consensus.count,
                    std::chrono::duration<double>(settings_.consensus.window).count(),
                    settings_.consensus.translation_m, settings_.consensus.rotation_deg);
        RCLCPP_INFO(get_logger(), "初值协方差使用配置的对角先验，位置方差 %.6f m²，姿态方差 %.6f rad²",
                    settings_.position_variance, settings_.rotation_variance);

        workers_ = std::make_unique<RelocalizationWorkers>(
            settings_.workers, [this](const auto &cloud) { return btc_->QueryOne(cloud); },
            [this](const auto &cloud, const auto &init) {
                Refinement result;
                result.called = icp_->relocalize(cloud, init, &result.result, &result.error);
                return result;
            },
            [logger = get_logger()](const auto &report) { log_task(logger, report); });
        const auto input_qos = rclcpp::QoS(settings_.sync_queue_size).reliable().durability_volatile();
        cloud_sub_ = create_subscription<CloudMessage>(settings_.cloud_topic, input_qos,
            [this](CloudMessage::ConstSharedPtr msg) {
                if (handoff_.can_search() && recovery_stamp_allowed(stamp_ns(msg->header.stamp))) {
                    const auto epoch = sync_.timeline().epoch;
                    on_input(sync_.cloud(std::move(msg), Clock::now()), epoch);
                }
            });
        odometry_sub_ = create_subscription<Odom>(settings_.odometry_topic, input_qos,
            [this](Odom::ConstSharedPtr msg, const rclcpp::MessageInfo &info) { on_odometry(*msg, info); });
        handoff_.waiting();
        reason_ = settings_.dry_run ? "WAIT_SYNC" : "WAIT_SUBSCRIBER";
        if (settings_.tracking_recovery) {
            reason_ = "WAIT_TRACKING_GENERATION";
            seed_serial_ = static_cast<std::uint64_t>(Clock::now().time_since_epoch().count());
            const auto latched = rclcpp::QoS(1).reliable().transient_local();
            lio_status_sub_ = create_subscription<LioTracking>("/fast_lio/tracking_status", latched,
                [this](LioTracking::ConstSharedPtr status) { on_lio_status(*status); });
            prior_status_sub_ = create_subscription<PriorTracking>("/prior_map_localization/tracking_status", latched,
                [this](PriorTracking::ConstSharedPtr status) { on_prior_status(*status); });
            create_seed_client();
        }
        last_reject_ = settings_.dry_run ? "" : "WAIT_SUBSCRIBER";
        timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] { tick(); });
        emit_status();
    }

private:
    using LioTracking = fast_lio::msg::TrackingStatus;
    using PriorTracking = prior_map_localization::msg::TrackingStatus;
    using Reinitialize = prior_map_localization::srv::Reinitialize;

    struct SeedAttempt {
        Reinitialize::Request::SharedPtr request;
        unsigned sends = 0;
        Clock::time_point retry_at{};
        bool acknowledged = false;
    };

    void create_seed_client() {
        seed_client_ = create_client<Reinitialize>("/prior_map_localization/reinitialize");
    }

    bool tracking_matches() const {
        const auto now = Clock::now();
        return lio_state_ && prior_state_ && lio_state_->state == LioTracking::TRACKING &&
            lio_state_->first_valid_ns > 0 && lio_state_->session_id == prior_state_->session_id &&
            lio_state_->epoch == prior_state_->epoch &&
            now - lio_received_ < std::chrono::milliseconds(750) &&
            now - prior_received_ < std::chrono::milliseconds(750);
    }

    bool recovery_stamp_allowed(std::int64_t stamp) const {
        return !settings_.tracking_recovery ||
            (tracking_matches() && prior_state_->state == PriorTracking::WAIT_SEED &&
             stamp >= std::max(lio_state_->first_valid_ns, prior_state_->first_valid_ns));
    }

    void reset_recovery_search(const std::string &reason) {
        pending_seed_.reset();
        handoff_.reset();
        sync_.reset();
        consensus_.reset();
        workers_->update_timeline(sync_.timeline(), false);
        recovery_ready_ = false;
        seed_client_.reset();
        create_seed_client();
        reason_ = reason;
        emit_status();
    }

    void on_lio_status(const LioTracking &status) {
        if (status.session_id.empty() || retired_lio_.count(status.session_id) ||
            (lio_state_ && lio_state_->session_id == status.session_id && status.sequence <= lio_state_->sequence)) {
            return;
        }
        const bool invalidated = lio_state_ && (status.session_id != lio_state_->session_id ||
            status.epoch != lio_state_->epoch ||
            (lio_state_->state == LioTracking::TRACKING && status.state != LioTracking::TRACKING));
        if (lio_state_ && lio_state_->session_id != status.session_id) {
            retired_lio_.insert(lio_state_->session_id);
        }
        lio_state_ = status;
        lio_received_ = Clock::now();
        if (invalidated) {
            reset_recovery_search(status.reason);
        }
    }

    void on_prior_status(const PriorTracking &status) {
        if (status.instance_id.empty() || retired_prior_.count(status.instance_id) ||
            (prior_state_ && prior_state_->instance_id == status.instance_id && status.sequence <= prior_state_->sequence)) {
            return;
        }
        const bool changed = prior_state_ && (status.instance_id != prior_state_->instance_id ||
            status.session_id != prior_state_->session_id || status.epoch != prior_state_->epoch ||
            status.generation != prior_state_->generation);
        if (prior_state_ && prior_state_->instance_id != status.instance_id) {
            retired_prior_.insert(prior_state_->instance_id);
        }
        prior_state_ = status;
        prior_received_ = Clock::now();
        if (changed) {
            reset_recovery_search(status.reason);
        }
    }

    void send_seed(Clock::time_point now) {
        if (!pending_seed_) {
            return;
        }
        auto &seed = *pending_seed_;
        const auto id = seed.request->request_id;
        ++seed.sends;
        seed.retry_at = now + std::chrono::milliseconds(750);
        if (!seed_client_->service_is_ready()) {
            return;
        }
        seed_client_->async_send_request(seed.request, [this, id](rclcpp::Client<Reinitialize>::SharedFuture result) {
            if (!pending_seed_ || pending_seed_->request->request_id != id || !tracking_matches()) {
                return;
            }
            const auto reply = result.get();
            const auto &request = *pending_seed_->request;
            if (reply->request_id != id || reply->session_id != request.session_id || reply->epoch != request.epoch ||
                reply->instance_id != request.instance_id || reply->generation != request.generation) {
                return;
            }
            if (reply->accepted && reply->applied_ns == stamp_ns(request.seed.header.stamp)) {
                pending_seed_->acknowledged = true;
                pending_seed_->retry_at = Clock::now() + std::chrono::seconds(2);
                reason_ = "SEED_ACKNOWLEDGED";
            } else if (reply->reason == "ODOMETRY_NOT_BRACKETED") {
                // The two subscribers may drain the same DDS stream at different rates.
                // Retry the identical stamped seed while its generation is still current.
                pending_seed_->retry_at = Clock::now() + std::chrono::milliseconds(75);
                reason_ = "WAIT_SEED_ODOMETRY";
            } else {
                // The timer clears the rejected attempt and its client.
                seed_rejection_ = reply->reason;
            }
        });
    }

    void refresh_recovery(Clock::time_point now) {
        const bool matching = tracking_matches();
        if (matching && prior_state_->state == PriorTracking::TRACKING && prior_state_->latest_pose_ns > 0 &&
            prior_state_->request_id > 0) {
            if (handoff_.state() != State::Standby) {
                if (pending_seed_ && prior_state_->request_id != pending_seed_->request->request_id) {
                    return;
                }
                handoff_.observe_localization(prior_state_->latest_pose_ns, sync_.timeline().epoch, now);
                if (handoff_.state() == State::Standby) {
                    pending_seed_.reset();
                    consensus_.reset();
                    workers_->update_timeline(sync_.timeline(), false);
                    reason_ = "HANDOFF_CONFIRMED";
                }
            }
            return;
        }
        if (!matching && (recovery_ready_ || pending_seed_ || handoff_.state() == State::Standby)) {
            reset_recovery_search("TRACKING_STATUS_UNAVAILABLE");
        }
        if (!seed_rejection_.empty()) {
            reset_recovery_search(std::exchange(seed_rejection_, {}));
        }
        if (pending_seed_ && now >= pending_seed_->retry_at) {
            if (pending_seed_->sends >= 3 || pending_seed_->acknowledged) {
                reset_recovery_search("SEED_CONFIRMATION_TIMEOUT");
            } else {
                send_seed(now);
            }
        }
        const bool ready = matching && prior_state_->state == PriorTracking::WAIT_SEED && seed_client_->service_is_ready();
        if (ready != recovery_ready_) {
            recovery_ready_ = ready;
            handoff_.set_prior_ready(ready);
            workers_->update_timeline(sync_.timeline(), handoff_.can_search());
            reason_ = ready ? "WAIT_SYNC" : "WAIT_TRACKING_GENERATION";
        }
    }

    struct LocalizationObservation {
        std::int64_t stamp;
        std::uint64_t epoch;
        Clock::time_point received;
        Gid publisher;
    };

    void on_odometry(const Odom &msg, const rclcpp::MessageInfo &info) {
        if (handoff_.state() == State::Standby || pending_seed_ ||
            !recovery_stamp_allowed(stamp_ns(msg.header.stamp))) {
            return;
        }
        const auto epoch = sync_.timeline().epoch;
        const auto gid = publisher_gid(info);
        if (gid != Gid{}) {
            if (input_gid_ && *input_gid_ != gid) {
                sync_.reset();
            }
            input_gid_ = gid;
        }
        on_input(sync_.odometry(msg, Clock::now()), epoch);
    }

    void on_input(FramePtr frame, std::uint64_t previous_epoch) {
        const auto timeline = sync_.timeline();
        if (timeline.epoch != previous_epoch) {
            consensus_.reset();
            last_localization_.reset();
            last_reject_ = "TIMELINE_RESET";
            if (!handoff_.sent()) {
                handoff_.waiting();
                reason_ = "TIMELINE_RESET";
            }
            RCLCPP_INFO(get_logger(), "输入时间线更新 epoch=%lu", static_cast<unsigned long>(timeline.epoch));
        }
        workers_->update_timeline(timeline, handoff_.can_search());
        if (frame && handoff_.can_search()) {
            const bool started = handoff_.state() == State::WaitInput;
            handoff_.synchronized();
            if (started) {
                reason_ = "SYNCED";
            }
            workers_->submit(std::move(frame));
        }
        if (last_status_state_ != handoff_.state()) {
            emit_status();
        }
    }

    std::optional<Gid> waiting_prior() {
        if (!initial_pub_ || initial_pub_->get_subscription_count() == 0) {
            return std::nullopt;
        }
        std::optional<Gid> prior;
        for (const auto &endpoint : get_subscriptions_info_by_topic(initial_pub_->get_topic_name())) {
            if (full_name(endpoint) != settings_.prior_node ||
                endpoint.topic_type() != "geometry_msgs/msg/PoseWithCovarianceStamped") {
                continue;
            }
            const auto qos = endpoint.qos_profile().get_rmw_qos_profile();
            if (prior || qos.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL) {
                return std::nullopt;
            }
            prior = endpoint.endpoint_gid();
        }
        return prior;
    }

    void on_localization(const Odom &msg, const rclcpp::MessageInfo &info) {
        if (settings_.dry_run || settings_.tracking_recovery || handoff_.state() == State::Standby) {
            return;
        }
        const auto stamp = stamp_ns(msg.header.stamp);
        if (stamp > 0 && msg.header.frame_id == settings_.map_frame &&
            msg.child_frame_id == settings_.body_frame && read_pose(msg.pose.pose)) {
            last_localization_ = LocalizationObservation{stamp, sync_.timeline().epoch, Clock::now(),
                                                         publisher_gid(info)};
        }
    }

    void refresh_prior(Clock::time_point now) {
        const auto timeline = sync_.timeline();
        if (last_localization_) {
            const auto &observed = *last_localization_;
            if (timeline.epoch == observed.epoch && timeline.latest_odom_ns > 0 &&
                Duration{std::abs(timeline.latest_odom_ns - observed.stamp)} <= settings_.workers.max_age &&
                now - observed.received <= settings_.workers.max_age) {
                try {
                    const auto endpoints = get_publishers_info_by_topic(localization_sub_->get_topic_name());
                    if (endpoints.size() == 1 && full_name(endpoints.front()) == settings_.prior_node &&
                        endpoints.front().topic_type() == "nav_msgs/msg/Odometry" &&
                        observed.publisher == endpoints.front().endpoint_gid()) {
                        handoff_.observe_localization(observed.stamp, observed.epoch, observed.received);
                        if (handoff_.state() == State::Standby) {
                            reason_ = handoff_.sent() ? "HANDOFF_CONFIRMED" : "PRIOR_ALREADY_LOCALIZING";
                            consensus_.reset();
                            workers_->request_stop();
                            return;
                        }
                    }
                } catch (const std::exception &error) {
                    last_reject_ = "LOCALIZATION_GRAPH_UNAVAILABLE";
                    RCLCPP_DEBUG(get_logger(), "%s", error.what());
                }
            }
        }
        if (handoff_.sent()) {
            return;
        }
        std::optional<Gid> ready;
        try {
            ready = waiting_prior();
        } catch (const std::exception &error) {
            RCLCPP_DEBUG(get_logger(), "%s", error.what());
        }
        if (ready != prior_gid_) {
            prior_gid_ = ready;
            handoff_.set_prior_ready(bool(ready));
            handoff_.waiting();
            sync_.reset();
            consensus_.reset();
            workers_->update_timeline(sync_.timeline(), handoff_.can_search());
            reason_ = ready ? "WAIT_SYNC" : "WAIT_SUBSCRIBER";
            if (ready) {
                RCLCPP_INFO(get_logger(), "已识别定位节点的初值订阅 %s", settings_.prior_node.c_str());
            } else {
                last_reject_ = "WAIT_SUBSCRIBER";
                RCLCPP_INFO(get_logger(), "定位节点的初值订阅已离开 %s", settings_.prior_node.c_str());
            }
        }
    }

    InitialPose make_message(const Verified &verified) const {
        InitialPose msg;
        msg.header.frame_id = settings_.map_frame;
        msg.header.stamp = verified.capture.stamp;
        const auto &T = verified.T_map_body;
        msg.pose.pose.position.x = T.translation().x();
        msg.pose.pose.position.y = T.translation().y();
        msg.pose.pose.position.z = T.translation().z();
        const Eigen::Quaterniond q = Eigen::Quaterniond(T.rotation()).normalized();
        msg.pose.pose.orientation.x = q.x();
        msg.pose.pose.orientation.y = q.y();
        msg.pose.pose.orientation.z = q.z();
        msg.pose.pose.orientation.w = q.w();
        for (const auto i : {0, 7, 14}) {
            msg.pose.covariance[i] = settings_.position_variance;
        }
        for (const auto i : {21, 28, 35}) {
            msg.pose.covariance[i] = settings_.rotation_variance;
        }
        return msg;
    }

    void on_verified(const Verified &verified, Clock::time_point now) {
        if (!is_fresh(verified.capture, sync_.timeline(), now, settings_.workers.max_age)) {
            ++dropped_stale_;
            last_reject_ = "STALE";
            return;
        }
        const bool consistent = consensus_.add(verified);
        handoff_.verification(consensus_.size(), consistent);
        if (!consistent) {
            reason_ = "COLLECTING_CONSENSUS";
            if (const auto &error = consensus_.error()) {
                reason_ = last_reject_ = "INCONSISTENT";
                RCLCPP_INFO(get_logger(),
                            "多帧一致性未通过 earlier_stamp_ns=%ld later_stamp_ns=%ld error_m=%.4f error_deg=%.4f",
                            static_cast<long>(error->earlier_stamp_ns), static_cast<long>(error->later_stamp_ns),
                            error->translation_m, error->rotation_deg);
            }
            return;
        }

        reason_ = "CONSENSUS";
        emit_status();
        const auto msg = make_message(verified);
        verified_pub_->publish(msg);
        if (settings_.dry_run) {
            return;
        }
        if (settings_.tracking_recovery) {
            if (!recovery_stamp_allowed(verified.capture.stamp_ns) || !recovery_ready_ ||
                !handoff_.try_send(verified.capture, sync_.timeline(), now, settings_.workers.max_age)) {
                return;
            }
            auto request = std::make_shared<Reinitialize::Request>();
            request->session_id = prior_state_->session_id;
            request->epoch = prior_state_->epoch;
            request->instance_id = prior_state_->instance_id;
            request->generation = prior_state_->generation;
            request->request_id = ++seed_serial_;
            request->seed = msg;
            request->fitness = verified.fitness;
            request->rmse_m = verified.rmse_m;
            pending_seed_ = SeedAttempt{std::move(request)};
            workers_->update_timeline(sync_.timeline(), false);
            reason_ = "SEED_SENT";
            send_seed(now);
            return;
        }
        refresh_prior(Clock::now());
        if (rclcpp::ok() && handoff_.try_send(verified.capture, sync_.timeline(), Clock::now(),
                                               settings_.workers.max_age)) {
            initial_pub_->publish(msg);
            workers_->request_stop();
            reason_ = "INITIAL_POSE_SENT";
            RCLCPP_INFO(get_logger(), "已交接初始位姿 stamp_ns=%ld seq=%lu",
                        static_cast<long>(verified.capture.stamp_ns), static_cast<unsigned long>(verified.capture.seq));
        } else if (handoff_.can_search() && handoff_.state() == State::Ready) {
            ++dropped_stale_;
            reason_ = last_reject_ = "STALE";
            consensus_.reset();
            handoff_.verification(0, false);
        }
    }

    void tick() {
        const auto now = Clock::now();
        if (settings_.tracking_recovery) {
            refresh_recovery(now);
        } else if (!settings_.dry_run && handoff_.state() != State::Standby && now >= next_graph_check_) {
            refresh_prior(now);
            next_graph_check_ = now + std::chrono::milliseconds(100);
        }
        handoff_.tick(now);
        if (handoff_.state() == State::HandoffTimeout && last_status_state_ != handoff_.state()) {
            reason_ = "HANDOFF_TIMEOUT";
            RCLCPP_WARN(get_logger(), "未在时限内收到定位节点的有效输出");
        }
        if (handoff_.can_search()) {
            consensus_.expire(sync_.timeline(), now);
            if (const auto result = workers_->take_verified()) {
                on_verified(*result, now);
            } else if (consensus_.size() == 0 &&
                       (handoff_.state() == State::Verifying || handoff_.state() == State::Ready)) {
                handoff_.verification(0, false);
                reason_ = "CONSENSUS_EXPIRED";
            }
        }
        if (last_status_state_ != handoff_.state() || now >= next_status_) {
            emit_status();
        }
    }

    void emit_status() {
        DiagnosticArray array;
        array.header.stamp = get_clock()->now();
        Diagnostic diag;
        const auto state = handoff_.state();
        diag.name = get_fully_qualified_name();
        diag.hardware_id = "go2";
        diag.level = state == State::HandoffTimeout ? Diagnostic::WARN : Diagnostic::OK;
        diag.message = state_name(state);
        const auto add = [&](const char *key, const std::string &value) {
            diag.values.emplace_back().set__key(key).set__value(value);
        };
        const auto count = [&](const char *key, auto value) { add(key, std::to_string(value)); };
        const auto worker = workers_ ? workers_->stats() : WorkerStats{};
        const auto sync = sync_.stats();
        const auto *task = worker.last_icp ? &*worker.last_icp : worker.last_btc ? &*worker.last_btc : nullptr;
        const auto *result = task && task->registration ? &*task->registration : nullptr;

        add("state", diag.message);
        add("dry_run", settings_.dry_run ? "true" : "false");
        count("method", static_cast<int>(settings_.workers.icp.registration.method));
        add("setting_path", settings_.setting_path);
        add("btc_db_file", settings_.btc_db_file);
        add("map_pcd_file", settings_.map_pcd_file);
        add("btc_min_score", metric(settings_.workers.min_btc_score));
        add("accept_fitness", metric(settings_.workers.icp.accept_fitness));
        add("accept_rmse", metric(settings_.workers.icp.accept_rmse));
        add("max_result_age_s", metric(std::chrono::duration<double>(settings_.workers.max_age).count()));
        count("consensus_count", settings_.consensus.count);
        add("consensus_window_s", metric(std::chrono::duration<double>(settings_.consensus.window).count()));
        add("consensus_translation_m", metric(settings_.consensus.translation_m));
        add("consensus_rotation_deg", metric(settings_.consensus.rotation_deg));
        add("btc_rate_hz", metric(1.0 / std::chrono::duration<double>(settings_.workers.btc_period).count()));
        add("icp_rate_hz", metric(1.0 / std::chrono::duration<double>(settings_.workers.icp_period).count()));
        add("reason", reason_);
        const auto &reject = reason_ == "INCONSISTENT" || worker.last_reject.empty() ? last_reject_ : worker.last_reject;
        add("last_reject_reason", reject.empty() ? sync.last_reject : reject);
        add("last_sync_reject", sync.last_reject);
        add("prior_ready", (settings_.tracking_recovery ? recovery_ready_ : bool(prior_gid_)) ? "true" : "false");
        if (settings_.tracking_recovery && prior_state_) {
            add("lio_session", prior_state_->session_id);
            count("lio_epoch", prior_state_->epoch);
            count("prior_generation", prior_state_->generation);
            count("seed_request_id", pending_seed_ ? pending_seed_->request->request_id : prior_state_->request_id);
        }
        count("epoch", sync_.timeline().epoch);
        count("sent_count", handoff_.sent());
        add("seq", task ? std::to_string(task->capture.seq) : "");
        add("stamp_ns", task ? std::to_string(task->capture.stamp_ns) : "");
        add("cand_id", task && task->candidate_id >= 0 ? std::to_string(task->candidate_id) : "");
        add("btc_score", task ? metric(task->btc_score) : "");
        add("fitness", result ? metric(result->fitness) : "");
        add("rmse_m", result ? metric(result->rmse) : "");
        add("source", result ? result->source : "");
        add("shift_m", result && result->source == "icp" ? metric(result->shift) : "");
        add("shift_yaw_deg", result && result->source == "icp" ? metric(result->shift_yaw_deg) : "");
        count("consensus_size", consensus_.size());
        const auto &error = consensus_.error();
        add("consensus_error_m", error ? metric(error->translation_m) : "");
        add("consensus_error_deg", error ? metric(error->rotation_deg) : "");
        count("sync_count", sync.paired);
        count("sync_evicted", sync.evicted);
        count("sync_duplicate_or_old", sync.duplicate_or_old);
        count("pending_cloud", sync.pending_cloud);
        count("pending_odom", sync.pending_odom);
        count("btc_count", worker.btc_count);
        count("hit_count", worker.hit_count);
        count("icp_count", worker.icp_count);
        count("fallback_count", worker.fallback_count);
        count("verified_count", worker.verified_count);
        count("dropped_stale", worker.dropped_stale + dropped_stale_);
        count("dropped_replaced", worker.dropped_replaced);
        add("btc_ms", task ? metric(task->btc_ms) : "");
        add("icp_ms", task ? metric(task->icp_ms) : "");
        add("result_age_ms", task ? metric(task->age_ms) : "");
        count("pending_btc", worker.pending_btc);
        count("pending_icp", worker.pending_icp);
        count("peak_pending_btc", worker.peak_pending_btc);
        count("peak_pending_icp", worker.peak_pending_icp);
        add("rss_kib", rss_kib());
        array.status.push_back(std::move(diag));
        status_pub_->publish(array);

        if (last_status_state_ != state) {
            RCLCPP_INFO(get_logger(), "state=%s epoch=%lu reason=%s", state_name(state),
                        static_cast<unsigned long>(sync_.timeline().epoch), reason_.c_str());
        }
        last_status_state_ = state;
        next_status_ = Clock::now() + std::chrono::seconds(1);
    }

    const Settings settings_;
    FrameSynchronizer sync_;
    Consensus consensus_;
    Handoff handoff_;
    std::unique_ptr<BtcDescManager> btc_;
    std::unique_ptr<fast_robust_icp::Relocalizer> icp_;
    std::optional<Gid> input_gid_;
    std::optional<Gid> prior_gid_;
    rclcpp::Subscription<LioTracking>::SharedPtr lio_status_sub_;
    rclcpp::Subscription<PriorTracking>::SharedPtr prior_status_sub_;
    rclcpp::Client<Reinitialize>::SharedPtr seed_client_;
    std::optional<LioTracking> lio_state_;
    std::optional<PriorTracking> prior_state_;
    std::unordered_set<std::string> retired_lio_, retired_prior_;
    std::optional<SeedAttempt> pending_seed_;
    std::string seed_rejection_;
    Clock::time_point lio_received_{}, prior_received_{};
    bool recovery_ready_ = false;
    std::uint64_t seed_serial_ = 0;
    std::optional<LocalizationObservation> last_localization_;
    std::optional<State> last_status_state_;
    Clock::time_point next_graph_check_{};
    Clock::time_point next_status_{};
    std::string reason_ = "LOAD_RESOURCES";
    std::string last_reject_;
    std::uint64_t dropped_stale_ = 0;
    rclcpp::Publisher<DiagnosticArray>::SharedPtr status_pub_;
    rclcpp::Publisher<InitialPose>::SharedPtr verified_pub_, initial_pub_;
    rclcpp::Subscription<CloudMessage>::SharedPtr cloud_sub_;
    rclcpp::Subscription<Odom>::SharedPtr odometry_sub_, localization_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::unique_ptr<RelocalizationWorkers> workers_;
};

}  // namespace btc_relocalization

int main(int argc, char **argv) {
    try {
        rclcpp::init(argc, argv);
        rclcpp::spin(std::make_shared<btc_relocalization::RelocalizationNode>());
        rclcpp::shutdown();
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("btc_relocalization_node"), "%s", error.what());
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        return 1;
    }
    return 0;
}
