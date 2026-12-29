#include "btc_relocalizer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

#include <sensor_msgs/msg/point_field.hpp>

namespace btc_relocalization {
namespace {
using Field                              = sensor_msgs::msg::PointField;
constexpr auto        rollback           = std::chrono::seconds(1);
constexpr std::size_t min_points         = 100;  // Relocalizer's minimum input cloud size.
constexpr double      degrees_per_radian = 180.0 / 3.14159265358979323846;

template <typename Scalar>
Scalar point_value(const std::uint8_t *data, bool swap_bytes) {
    Scalar value;
    if (swap_bytes) {
        std::reverse_copy(data, data + sizeof(value), reinterpret_cast<std::uint8_t *>(&value));
    } else {
        std::memcpy(&value, data, sizeof(value));
    }
    return value;
}

std::size_t field_size(const Field &field) {
    switch (field.datatype) {
        case Field::INT8:
        case Field::UINT8:
            return 1;
        case Field::INT16:
        case Field::UINT16:
            return 2;
        case Field::INT32:
        case Field::UINT32:
        case Field::FLOAT32:
            return 4;
        case Field::FLOAT64:
            return 8;
        default:
            return 0;
    }
}

const Field *find_field(const CloudMessage &msg, const char *name) {
    const auto field =
        std::find_if(msg.fields.begin(), msg.fields.end(), [name](const auto &item) { return item.name == name; });
    if (field == msg.fields.end() || field->count != 1 || field_size(*field) == 0 ||
        std::uint64_t{field->offset} + field_size(*field) > msg.point_step) {
        return nullptr;
    }
    return &*field;
}

double read_field(const std::uint8_t *point, const Field &field, bool swap) {
    const auto *data = point + field.offset;
    switch (field.datatype) {
        case Field::INT8:
            return point_value<std::int8_t>(data, false);
        case Field::UINT8:
            return *data;
        case Field::INT16:
            return point_value<std::int16_t>(data, swap);
        case Field::UINT16:
            return point_value<std::uint16_t>(data, swap);
        case Field::INT32:
            return point_value<std::int32_t>(data, swap);
        case Field::UINT32:
            return point_value<std::uint32_t>(data, swap);
        case Field::FLOAT64:
            return point_value<double>(data, swap);
        default:
            return point_value<float>(data, swap);
    }
}

bool fits_float(double value) {
    return std::isfinite(value) && std::abs(value) <= std::numeric_limits<float>::max();
}

double milliseconds(Clock::duration duration) {
    return std::chrono::duration<double, std::milli>(duration).count();
}
}  // namespace

std::int64_t stamp_ns(const builtin_interfaces::msg::Time &stamp) {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) {
        return 0;
    }
    return std::int64_t{stamp.sec} * 1000000000 + stamp.nanosec;
}

std::optional<Eigen::Isometry3d> read_pose(const geometry_msgs::msg::Pose &pose) {
    const Eigen::Vector3d translation(pose.position.x, pose.position.y, pose.position.z);
    Eigen::Quaterniond    rotation(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    const double          norm = rotation.coeffs().stableNorm();
    if (!translation.allFinite() || !rotation.coeffs().allFinite() || !std::isfinite(norm) || norm < 1e-9) {
        return std::nullopt;
    }
    rotation.coeffs() /= norm;
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.linear()          = rotation.toRotationMatrix();
    transform.translation()     = translation;
    return transform;
}

BodyCloud::ConstPtr read_body_cloud(const CloudMessage &msg) {
    const auto row_bytes = std::uint64_t{msg.width} * msg.point_step;
    if (msg.width == 0 || msg.height == 0 || row_bytes > msg.row_step ||
        std::uint64_t{msg.row_step} * msg.height > msg.data.size()) {
        return {};
    }
    const std::array<const Field *, 3> xyz{find_field(msg, "x"), find_field(msg, "y"), find_field(msg, "z")};
    if (std::any_of(xyz.begin(), xyz.end(), [](const auto *field) { return field == nullptr; })) {
        return {};
    }
    const Field        *intensity = find_field(msg, "intensity");
    const std::uint16_t marker    = 1;
    const bool          swap      = msg.is_bigendian != (*reinterpret_cast<const std::uint8_t *>(&marker) == 0);
    BodyCloud::Ptr      cloud(new BodyCloud);
    cloud->reserve(std::size_t{msg.width} * msg.height);
    for (std::size_t row = 0; row < msg.height; ++row) {
        const auto *point = msg.data.data() + row * msg.row_step;
        for (std::size_t col = 0; col < msg.width; ++col, point += msg.point_step) {
            const double x = read_field(point, *xyz[0], swap);
            const double y = read_field(point, *xyz[1], swap);
            const double z = read_field(point, *xyz[2], swap);
            if (!fits_float(x) || !fits_float(y) || !fits_float(z)) {
                continue;
            }
            pcl::PointXYZI p;
            p.x = static_cast<float>(x);
            p.y = static_cast<float>(y);
            p.z = static_cast<float>(z);
            if (p.x == 0 && p.y == 0 && p.z == 0) {
                continue;
            }
            const double value = intensity ? read_field(point, *intensity, swap) : 0.0;
            p.intensity        = fits_float(value) ? static_cast<float>(value) : 0.0f;
            cloud->push_back(p);
        }
    }
    return cloud;
}

FrameSynchronizer::FrameSynchronizer(std::size_t capacity, std::string odom_frame, std::string body_frame)
    : capacity_(capacity)
    , odom_frame_(std::move(odom_frame))
    , body_frame_(std::move(body_frame))
    , last_cloud_frame_(body_frame_)
    , last_odom_frames_(odom_frame_, body_frame_) {}

void FrameSynchronizer::reset() {
    ++timeline_.epoch;
    timeline_.latest_odom_ns = 0;
    last_paired_             = 0;
    clouds_.clear();
    odometry_.clear();
}

SyncStats FrameSynchronizer::stats() const {
    auto stats          = stats_;
    stats.pending_cloud = clouds_.size();
    stats.pending_odom  = odometry_.size();
    return stats;
}

bool FrameSynchronizer::reject_old(std::int64_t stamp) {
    if (stamp <= last_paired_) {
        ++stats_.duplicate_or_old;
        return true;
    }
    return false;
}

FramePtr FrameSynchronizer::cloud(CloudMessage::ConstSharedPtr msg, Clock::time_point received) {
    if (msg->header.frame_id != last_cloud_frame_) {
        last_cloud_frame_ = msg->header.frame_id;
        reset();
    }
    const auto stamp = stamp_ns(msg->header.stamp);
    if (msg->header.frame_id != body_frame_ || stamp == 0) {
        stats_.last_reject = "CLOUD_HEADER";
        return {};
    }
    if (reject_old(stamp)) {
        return {};
    }
    const auto inserted = clouds_.try_emplace(stamp, CloudSample{std::move(msg), received}).second;
    if (!inserted) {
        ++stats_.duplicate_or_old;
        return {};
    }
    auto frame = pair(stamp);
    enforce_capacity();
    return frame;
}

FramePtr FrameSynchronizer::odometry(const nav_msgs::msg::Odometry &msg, Clock::time_point received) {
    const auto frames = std::make_pair(msg.header.frame_id, msg.child_frame_id);
    if (frames != last_odom_frames_) {
        last_odom_frames_ = frames;
        reset();
    }
    const auto stamp = stamp_ns(msg.header.stamp);
    const auto pose  = read_pose(msg.pose.pose);
    if (frames.first != odom_frame_ || frames.second != body_frame_ || stamp == 0 || !pose) {
        stats_.last_reject = "ODOMETRY_HEADER_OR_POSE";
        return {};
    }
    if (Duration{timeline_.latest_odom_ns - stamp} > rollback) {
        reset();
    }
    timeline_.latest_odom_ns = std::max(timeline_.latest_odom_ns, stamp);
    if (reject_old(stamp)) {
        return {};
    }
    const auto inserted = odometry_.try_emplace(stamp, OdomSample{*pose, received}).second;
    if (!inserted) {
        ++stats_.duplicate_or_old;
        return {};
    }
    auto frame = pair(stamp);
    enforce_capacity();
    return frame;
}

FramePtr FrameSynchronizer::pair(std::int64_t stamp) {
    const auto cloud = clouds_.find(stamp);
    const auto odom  = odometry_.find(stamp);
    if (cloud == clouds_.end() || odom == odometry_.end()) {
        return {};
    }
    auto frame     = std::make_shared<Frame>();
    frame->capture = {timeline_.epoch,
                      ++seq_,
                      stamp,
                      cloud->second.cloud->header.stamp,
                      std::min(cloud->second.received, odom->second.received),
                      odom->second.pose};
    frame->cloud   = std::move(cloud->second.cloud);
    last_paired_   = stamp;
    ++stats_.paired;
    clouds_.erase(clouds_.begin(), std::next(cloud));
    odometry_.erase(odometry_.begin(), std::next(odom));
    return frame;
}

void FrameSynchronizer::enforce_capacity() {
    if (clouds_.size() > capacity_) {
        clouds_.erase(clouds_.begin());
        ++stats_.evicted;
    }
    if (odometry_.size() > capacity_) {
        odometry_.erase(odometry_.begin());
        ++stats_.evicted;
    }
}

bool is_fresh(const Capture &capture, Timeline current, Clock::time_point now, Duration max_age) {
    return capture.epoch == current.epoch && capture.stamp_ns > 0 && current.latest_odom_ns >= capture.stamp_ns &&
           Duration{current.latest_odom_ns - capture.stamp_ns} <= max_age && now - capture.received <= max_age;
}

void Consensus::expire(Timeline timeline, Clock::time_point now) {
    while (!results_.empty()) {
        const auto &capture = results_.front().capture;
        if (capture.epoch == timeline.epoch &&
            Duration{timeline.latest_odom_ns - capture.stamp_ns} <= options_.window &&
            now - capture.received <= options_.window) {
            break;
        }
        results_.pop_front();
        error_.reset();
    }
}

bool Consensus::add(const Verified &result) {
    error_.reset();
    if (!results_.empty() && results_.back().capture.epoch != result.capture.epoch) {
        reset();
    }
    if (!results_.empty() && result.capture.stamp_ns <= results_.back().capture.stamp_ns) {
        return false;
    }
    expire({result.capture.epoch, result.capture.stamp_ns}, result.capture.received);
    results_.push_back(result);
    while (results_.size() > options_.count) {
        results_.pop_front();
    }
    if (results_.size() < options_.count) {
        return false;
    }
    for (std::size_t i = 0; i < results_.size(); ++i) {
        for (std::size_t j = i + 1; j < results_.size(); ++j) {
            const auto             &latest    = results_[j];
            const Eigen::Isometry3d predicted = results_[i].T_map_odom * latest.capture.T_odom_body;
            const Eigen::Isometry3d residual  = predicted.inverse() * latest.T_map_body;
            const double            angle =
                std::acos(std::clamp((residual.linear().trace() - 1.0) / 2.0, -1.0, 1.0)) * degrees_per_radian;
            const double distance = residual.translation().norm();
            if (!residual.matrix().allFinite() || distance > options_.translation_m || angle > options_.rotation_deg) {
                error_ = ConsensusError{results_[i].capture.stamp_ns, latest.capture.stamp_ns, distance, angle};
                return false;
            }
        }
    }
    return true;
}

const char *icp_rejection(const Refinement                    &refinement,
                          const Eigen::Isometry3d             &init,
                          const fast_robust_icp::RelocOptions &options) {
    if (!refinement.called) {
        return "ICP_ERROR";
    }
    const auto &result = refinement.result;
    if (result.source == "init") {
        return "ICP_FALLBACK";
    }
    if (!result.ok || result.source != "icp" || !is_rigid_transform(result.transform) ||
        !std::isfinite(result.fitness) || result.fitness < options.accept_fitness || result.fitness > 1 ||
        !std::isfinite(result.rmse) || result.rmse < 0 || result.rmse > options.accept_rmse ||
        !std::isfinite(result.fitness_init) || !std::isfinite(result.fitness_solved) ||
        !std::isfinite(result.rmse_init) || !std::isfinite(result.rmse_solved) || !std::isfinite(result.shift) ||
        result.shift < 0 || !std::isfinite(result.shift_yaw_deg)) {
        return "ICP_QUALITY";
    }
    const Eigen::Vector3d correction = result.transform.topRightCorner<3, 1>() - init.translation();
    if (correction.head<2>().norm() > std::min(options.max_shift_xy, options.max_refine_shift_xy) ||
        std::abs(correction.z()) > std::min(options.max_shift_z, options.max_refine_shift_z) ||
        std::abs(result.shift_yaw_deg) > std::min(options.max_shift_yaw_deg, options.max_refine_yaw_deg)) {
        return "ICP_QUALITY";
    }
    return nullptr;
}

Verified verified_pose(const Capture &capture, const fast_robust_icp::RelocResult &result) {
    const Eigen::Isometry3d T_map_body(result.transform);
    return {capture, T_map_body, T_map_body * capture.T_odom_body.inverse(), result.fitness, result.rmse};
}

const char *state_name(State state) {
    switch (state) {
        case State::Loading:
            return "LOADING";
        case State::WaitInput:
            return "WAIT_INPUT";
        case State::Searching:
            return "SEARCHING";
        case State::Verifying:
            return "VERIFYING";
        case State::Ready:
            return "READY";
        case State::WaitHandoff:
            return "WAIT_HANDOFF";
        case State::Standby:
            return "STANDBY";
        case State::HandoffTimeout:
            return "HANDOFF_TIMEOUT";
    }
    return "UNKNOWN";
}

bool Handoff::can_search() const {
    return state_ != State::Loading && state_ != State::Standby && !sent() && (dry_run_ || prior_ready_);
}

void Handoff::reset() {
    state_ = State::WaitInput;
    prior_ready_ = false;
    sent_at_.reset();
    sent_epoch_ = 0;
    sent_stamp_ = 0;
}

void Handoff::waiting() {
    if (!sent() && state_ != State::Standby) {
        state_ = State::WaitInput;
    }
}

void Handoff::set_prior_ready(bool ready) {
    if (!dry_run_ && prior_ready_ != ready) {
        prior_ready_ = ready;
        waiting();
    }
}

void Handoff::synchronized() {
    if (state_ == State::WaitInput && can_search()) {
        state_ = State::Searching;
    }
}

void Handoff::verification(std::size_t count, bool consistent) {
    if (state_ == State::Searching || state_ == State::Verifying || state_ == State::Ready) {
        state_ = consistent ? State::Ready : count > 0 ? State::Verifying : State::Searching;
    }
}

bool Handoff::try_send(const Capture &capture, Timeline current, Clock::time_point now, Duration max_age) {
    if (dry_run_ || !can_search() || state_ != State::Ready || !is_fresh(capture, current, now, max_age)) {
        return false;
    }
    sent_at_    = now;
    sent_epoch_ = capture.epoch;
    sent_stamp_ = capture.stamp_ns;
    state_      = State::WaitHandoff;
    return true;
}

void Handoff::observe_localization(std::int64_t stamp, std::uint64_t epoch, Clock::time_point received) {
    if (!dry_run_ && (!sent() || (received >= *sent_at_ && epoch == sent_epoch_ && stamp >= sent_stamp_))) {
        state_ = State::Standby;
    }
}

void Handoff::tick(Clock::time_point now) {
    if (state_ == State::WaitHandoff && now - *sent_at_ >= timeout_) {
        state_ = State::HandoffTimeout;
    }
}

RelocalizationWorkers::RelocalizationWorkers(WorkerOptions options, Query query, Refine refine, Report report)
    : options_(std::move(options)), query_(std::move(query)), refine_(std::move(refine)), report_(std::move(report)) {
    btc_thread_ = std::thread(&RelocalizationWorkers::btc_loop, this);
    try {
        icp_thread_ = std::thread(&RelocalizationWorkers::icp_loop, this);
    } catch (...) {
        request_stop();
        btc_thread_.join();
        throw;
    }
}

RelocalizationWorkers::~RelocalizationWorkers() {
    request_stop();
    btc_thread_.join();
    icp_thread_.join();
}

void RelocalizationWorkers::clear_pending() {
    pending_btc_.reset();
    pending_icp_.reset();
    finished_.reset();
}

void RelocalizationWorkers::request_stop() {
    {
        std::lock_guard lock(mutex_);
        stopping_ = true;
        clear_pending();
    }
    cv_.notify_all();
}

void RelocalizationWorkers::update_timeline(Timeline timeline, bool active) {
    {
        std::lock_guard lock(mutex_);
        if (timeline_.epoch != timeline.epoch || active_ != active) {
            clear_pending();
            stats_.last_btc.reset();
            stats_.last_icp.reset();
            stats_.last_reject.clear();
        }
        timeline_ = timeline;
        active_   = active;
    }
    cv_.notify_all();
}

void RelocalizationWorkers::submit(FramePtr frame) {
    {
        std::lock_guard lock(mutex_);
        if (stopping_ || !active_ || frame->capture.epoch != timeline_.epoch) {
            return;
        }
        if (pending_btc_) {
            ++stats_.dropped_replaced;
        }
        pending_btc_            = std::move(frame);
        stats_.peak_pending_btc = true;
    }
    cv_.notify_all();
}

std::optional<Verified> RelocalizationWorkers::take_verified() {
    std::lock_guard lock(mutex_);
    return std::exchange(finished_, std::nullopt);
}

WorkerStats RelocalizationWorkers::stats() const {
    std::lock_guard lock(mutex_);
    auto            stats = stats_;
    stats.pending_btc     = bool(pending_btc_);
    stats.pending_icp     = bool(pending_icp_);
    return stats;
}

template <typename Work>
bool RelocalizationWorkers::wait_for_work(std::unique_lock<std::mutex> &lock,
                                          const Work                   &pending,
                                          Clock::time_point             start) {
    while (!stopping_) {
        cv_.wait(lock, [&] { return stopping_ || pending; });
        cv_.wait_until(lock, start, [&] { return stopping_ || !pending; });
        if (!stopping_ && pending) {
            return true;
        }
    }
    return false;
}

std::string RelocalizationWorkers::invalid_reason(const Capture &capture, Clock::time_point now) const {
    if (stopping_ || !active_ || capture.epoch != timeline_.epoch) {
        return "CANCELLED";
    }
    if (!is_fresh(capture, timeline_, now, options_.max_age)) {
        return "STALE";
    }
    return {};
}

void RelocalizationWorkers::record(const TaskReport &report) {
    if (report.rejection == "STALE") {
        ++stats_.dropped_stale;
    }
    if (!report.icp && report.btc_score) {
        ++stats_.hit_count;
    }
    if (report.registration && report.registration->source == "init") {
        ++stats_.fallback_count;
    }
    if (report.capture.epoch == timeline_.epoch && report.rejection != "CANCELLED") {
        (report.icp ? stats_.last_icp : stats_.last_btc) = report;
        if (!report.rejection.empty()) {
            stats_.last_reject = report.rejection;
        }
    }
}

void RelocalizationWorkers::btc_loop() {
    Clock::time_point next{};
    for (;;) {
        std::unique_lock lock(mutex_);
        if (!wait_for_work(lock, pending_btc_, next)) {
            return;
        }
        auto       frame = std::exchange(pending_btc_, {});
        const auto start = Clock::now();
        TaskReport report;
        report.capture   = frame->capture;
        report.rejection = invalid_reason(report.capture, start);
        if (report.rejection.empty()) {
            ++stats_.btc_count;
            next = start + options_.btc_period;
            lock.unlock();
            BodyCloud::ConstPtr          cloud;
            std::optional<BtcQueryMatch> match;
            try {
                cloud = read_body_cloud(*frame->cloud);
                if (!cloud || cloud->size() < min_points) {
                    report.rejection = "CLOUD_POINTS";
                } else {
                    match = query_(cloud);
                    if (!match || match->candidate_id < 0 ||
                        match->candidate_id >= static_cast<int>(kMaxBtcDatabaseFrames) ||
                        !std::isfinite(match->score) || match->score < 0 || match->score > 1 ||
                        !is_rigid_transform(match->T_map_query.matrix())) {
                        report.rejection = "NO_MATCH";
                    } else {
                        report.btc_score    = match->score;
                        report.candidate_id = match->candidate_id;
                        if (match->score < options_.min_btc_score) {
                            report.rejection = "BTC_SCORE";
                        }
                    }
                }
            } catch (const std::exception &error) {
                report.rejection = "BTC_ERROR";
                report.detail    = error.what();
            }
            report.btc_ms = milliseconds(Clock::now() - start);
            lock.lock();
            const auto invalid = invalid_reason(report.capture, Clock::now());
            if (!invalid.empty()) {
                report.rejection = invalid;
            }
            if (report.rejection.empty()) {
                if (pending_icp_) {
                    ++stats_.dropped_replaced;
                }
                pending_icp_            = Candidate{report.capture, std::move(cloud), *match, *report.btc_ms};
                stats_.peak_pending_icp = true;
                cv_.notify_all();
            }
        }
        report.age_ms = milliseconds(Clock::now() - report.capture.received);
        record(report);
        lock.unlock();
        if (report_) {
            report_(report);
        }
    }
}

void RelocalizationWorkers::icp_loop() {
    Clock::time_point next{};
    for (;;) {
        std::unique_lock lock(mutex_);
        if (!wait_for_work(lock, pending_icp_, next)) {
            return;
        }
        auto candidate = std::move(*pending_icp_);
        pending_icp_.reset();
        const auto start = Clock::now();
        TaskReport report;
        report.icp          = true;
        report.capture      = candidate.capture;
        report.candidate_id = candidate.match.candidate_id;
        report.btc_score    = candidate.match.score;
        report.btc_ms       = candidate.btc_ms;
        report.rejection    = invalid_reason(report.capture, start);
        if (report.rejection.empty()) {
            ++stats_.icp_count;
            next = start + options_.icp_period;
            lock.unlock();
            Refinement refined;
            try {
                Eigen::Matrix3Xd source(3, candidate.cloud->size());
                for (Eigen::Index i = 0; i < source.cols(); ++i) {
                    source.col(i) = (*candidate.cloud)[i].getVector3fMap().cast<double>();
                }
                refined = refine_(source, candidate.match.T_map_query.matrix());
                if (refined.called) {
                    report.registration = refined.result;
                }
                if (const char *reason = icp_rejection(refined, candidate.match.T_map_query, options_.icp)) {
                    report.rejection = reason;
                }
                report.detail = refined.called ? refined.result.note : refined.error;
            } catch (const std::exception &error) {
                report.rejection = "ICP_ERROR";
                report.detail    = error.what();
            }
            report.icp_ms = milliseconds(Clock::now() - start);
            lock.lock();
            const auto invalid = invalid_reason(report.capture, Clock::now());
            if (!invalid.empty()) {
                report.rejection = invalid;
            }
            if (report.rejection.empty()) {
                auto verified = verified_pose(report.capture, refined.result);
                if (is_rigid_transform(verified.T_map_odom.matrix())) {
                    if (finished_) {
                        ++stats_.dropped_replaced;
                    }
                    finished_ = std::move(verified);
                    ++stats_.verified_count;
                } else {
                    report.rejection = "ICP_QUALITY";
                }
            }
        }
        report.age_ms = milliseconds(Clock::now() - report.capture.received);
        record(report);
        lock.unlock();
        if (report_) {
            report_(report);
        }
    }
}

}  // namespace btc_relocalization
