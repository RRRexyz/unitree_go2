#ifndef BTC_RELOCALIZER_HPP
#define BTC_RELOCALIZER_HPP

#include "btc.h"
#include "fast_robust_icp/relocalization.h"

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace btc_relocalization {

using Clock = std::chrono::steady_clock;
using Duration = std::chrono::nanoseconds;
using CloudMessage = sensor_msgs::msg::PointCloud2;
using BodyCloud = pcl::PointCloud<pcl::PointXYZI>;

std::int64_t stamp_ns(const builtin_interfaces::msg::Time &stamp);
std::optional<Eigen::Isometry3d> read_pose(const geometry_msgs::msg::Pose &pose);
BodyCloud::ConstPtr read_body_cloud(const CloudMessage &message);

struct Timeline {
    std::uint64_t epoch = 0;
    std::int64_t latest_odom_ns = 0;
};

struct Capture {
    std::uint64_t epoch = 0;
    std::uint64_t seq = 0;
    std::int64_t stamp_ns = 0;
    builtin_interfaces::msg::Time stamp;
    Clock::time_point received;
    Eigen::Isometry3d T_odom_body = Eigen::Isometry3d::Identity();
};

struct Frame {
    Capture capture;
    CloudMessage::ConstSharedPtr cloud;
};
using FramePtr = std::shared_ptr<const Frame>;

struct SyncStats {
    std::uint64_t paired = 0;
    std::uint64_t evicted = 0;
    std::uint64_t duplicate_or_old = 0;
    std::size_t pending_cloud = 0;
    std::size_t pending_odom = 0;
    std::string last_reject;
};

class FrameSynchronizer {
public:
    FrameSynchronizer(std::size_t capacity, std::string odom_frame, std::string body_frame);
    FramePtr cloud(CloudMessage::ConstSharedPtr msg, Clock::time_point received);
    FramePtr odometry(const nav_msgs::msg::Odometry &msg, Clock::time_point received);
    void reset();
    Timeline timeline() const { return timeline_; }
    SyncStats stats() const;

private:
    struct CloudSample {
        CloudMessage::ConstSharedPtr cloud;
        Clock::time_point received;
    };
    struct OdomSample {
        Eigen::Isometry3d pose;
        Clock::time_point received;
    };

    FramePtr pair(std::int64_t stamp);
    bool reject_old(std::int64_t stamp);
    void enforce_capacity();

    const std::size_t capacity_;
    const std::string odom_frame_;
    const std::string body_frame_;
    std::string last_cloud_frame_;
    std::pair<std::string, std::string> last_odom_frames_;
    std::map<std::int64_t, CloudSample> clouds_;
    std::map<std::int64_t, OdomSample> odometry_;
    Timeline timeline_;
    std::int64_t last_paired_ = 0;
    std::uint64_t seq_ = 0;
    SyncStats stats_;
};

bool is_fresh(const Capture &capture, Timeline current, Clock::time_point now, Duration max_age);

struct Verified {
    Capture capture;
    Eigen::Isometry3d T_map_body;
    Eigen::Isometry3d T_map_odom;
    double fitness = 0.0;
    double rmse_m = 0.0;
};

struct ConsensusOptions {
    std::size_t count = 3;
    Duration window = std::chrono::seconds(5);
    double translation_m = 0.30;
    double rotation_deg = 3.0;
};

struct ConsensusError {
    std::int64_t earlier_stamp_ns;
    std::int64_t later_stamp_ns;
    double translation_m;
    double rotation_deg;
};

class Consensus {
public:
    explicit Consensus(ConsensusOptions options) : options_(options) {}
    void reset() {
        results_.clear();
        error_.reset();
    }
    void expire(Timeline timeline, Clock::time_point now);
    bool add(const Verified &result);
    std::size_t size() const { return results_.size(); }
    const std::optional<ConsensusError> &error() const { return error_; }

private:
    ConsensusOptions options_;
    std::deque<Verified> results_;
    std::optional<ConsensusError> error_;
};

struct Refinement {
    bool called = false;
    fast_robust_icp::RelocResult result;
    std::string error;
};

const char *icp_rejection(const Refinement &refinement, const Eigen::Isometry3d &init,
                          const fast_robust_icp::RelocOptions &options);
Verified verified_pose(const Capture &capture, const fast_robust_icp::RelocResult &result);

enum class State { Loading, WaitInput, Searching, Verifying, Ready, WaitHandoff, Standby, HandoffTimeout };
const char *state_name(State state);

class Handoff {
public:
    Handoff(bool dry_run, Duration timeout) : dry_run_(dry_run), timeout_(timeout) {}
    State state() const { return state_; }
    bool sent() const { return sent_at_.has_value(); }
    bool can_search() const;
    void reset();
    void waiting();
    void set_prior_ready(bool ready);
    void synchronized();
    void verification(std::size_t count, bool consistent);
    bool try_send(const Capture &capture, Timeline current, Clock::time_point now, Duration max_age);
    void observe_localization(std::int64_t stamp, std::uint64_t epoch, Clock::time_point received);
    void tick(Clock::time_point now);

private:
    const bool dry_run_;
    const Duration timeout_;
    State state_ = State::Loading;
    bool prior_ready_ = false;
    std::optional<Clock::time_point> sent_at_;
    std::uint64_t sent_epoch_ = 0;
    std::int64_t sent_stamp_ = 0;
};

struct WorkerOptions {
    Duration btc_period = std::chrono::milliseconds(200);
    Duration icp_period = std::chrono::seconds(1);
    Duration max_age = std::chrono::seconds(2);
    double min_btc_score = 0.30;
    fast_robust_icp::RelocOptions icp;
};

struct TaskReport {
    Capture capture;
    bool icp = false;
    int candidate_id = -1;
    std::optional<double> btc_score;
    std::optional<double> btc_ms;
    std::optional<double> icp_ms;
    std::optional<fast_robust_icp::RelocResult> registration;
    double age_ms = 0;
    std::string rejection;
    std::string detail;
};

struct WorkerStats {
    std::uint64_t btc_count = 0;
    std::uint64_t hit_count = 0;
    std::uint64_t icp_count = 0;
    std::uint64_t fallback_count = 0;
    std::uint64_t verified_count = 0;
    std::uint64_t dropped_stale = 0;
    std::uint64_t dropped_replaced = 0;
    bool pending_btc = false;
    bool pending_icp = false;
    bool peak_pending_btc = false;
    bool peak_pending_icp = false;
    std::string last_reject;
    std::optional<TaskReport> last_btc;
    std::optional<TaskReport> last_icp;
};

class RelocalizationWorkers {
public:
    using Query = std::function<std::optional<BtcQueryMatch>(const BodyCloud::ConstPtr &)>;
    using Refine = std::function<Refinement(const Eigen::Matrix3Xd &, const Eigen::Matrix4d &)>;
    using Report = std::function<void(const TaskReport &)>;

    RelocalizationWorkers(WorkerOptions options, Query query, Refine refine, Report report);
    ~RelocalizationWorkers();

    void update_timeline(Timeline timeline, bool active);
    void submit(FramePtr frame);
    std::optional<Verified> take_verified();
    WorkerStats stats() const;
    void request_stop();

private:
    struct Candidate {
        Capture capture;
        BodyCloud::ConstPtr cloud;
        BtcQueryMatch match;
        double btc_ms;
    };

    template <typename Work>
    bool wait_for_work(std::unique_lock<std::mutex> &lock, const Work &pending, Clock::time_point start);
    std::string invalid_reason(const Capture &capture, Clock::time_point now) const;
    void clear_pending();
    void btc_loop();
    void icp_loop();
    void record(const TaskReport &report);

    const WorkerOptions options_;
    const Query query_;
    const Refine refine_;
    const Report report_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    Timeline timeline_;
    bool active_ = false;
    bool stopping_ = false;
    FramePtr pending_btc_;
    std::optional<Candidate> pending_icp_;
    std::optional<Verified> finished_;
    WorkerStats stats_;
    std::thread btc_thread_;
    std::thread icp_thread_;
};

}  // namespace btc_relocalization

#endif  // BTC_RELOCALIZER_HPP
