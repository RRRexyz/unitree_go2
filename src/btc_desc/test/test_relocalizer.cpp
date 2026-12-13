#include "btc_relocalizer.hpp"

#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>

#include <cmath>
#include <cstring>
#include <filesystem>
#include <limits>
#include <mutex>
#include <vector>

#include <unistd.h>

namespace {
using namespace btc_relocalization;
using namespace std::chrono_literals;
using Odom = nav_msgs::msg::Odometry;

builtin_interfaces::msg::Time time_message(std::int64_t nanoseconds) {
    builtin_interfaces::msg::Time stamp;
    stamp.sec = nanoseconds / 1000000000;
    stamp.nanosec = nanoseconds % 1000000000;
    return stamp;
}

CloudMessage::SharedPtr cloud_message(std::int64_t stamp, float id = 1.0f) {
    auto msg = std::make_shared<CloudMessage>();
    msg->header.frame_id = "body";
    msg->header.stamp = time_message(stamp);
    msg->width = 101;
    msg->height = 1;
    msg->point_step = 20;
    msg->row_step = msg->width * msg->point_step + 5;
    msg->data.resize(msg->row_step, 0);
    for (const auto *axis : {"z", "x", "y"}) {
        auto &field = msg->fields.emplace_back();
        field.name = axis;
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        field.offset = msg->fields.size() * sizeof(float);
    }
    for (std::size_t i = 0; i < msg->width; ++i) {
        const float xyz[3] = {3.0f, id, 2.0f};
        std::memcpy(msg->data.data() + i * msg->point_step + sizeof(float), xyz, sizeof(xyz));
    }
    return msg;
}

Odom odometry(std::int64_t stamp) {
    Odom msg;
    msg.header.frame_id = "camera_init";
    msg.child_frame_id = "body";
    msg.header.stamp = time_message(stamp);
    msg.pose.pose.position.x = 2.0;
    msg.pose.pose.orientation.w = 2.0;
    return msg;
}

Eigen::Isometry3d transform(const Eigen::Vector3d &translation, double roll, double pitch, double yaw) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = translation;
    pose.linear() = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                     Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                     Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
    return pose;
}

TEST(FrameSync, ExactStampBoundedCachesAndEpoch) {
    const auto now = Clock::now();
    const std::int64_t t = 1234567890123;
    FrameSynchronizer sync(2, "camera_init", "body");
    EXPECT_FALSE(sync.cloud(cloud_message(t), now));
    EXPECT_FALSE(sync.odometry(odometry(t + 1), now));
    const auto first = sync.odometry(odometry(t), now);
    ASSERT_TRUE(first);
    EXPECT_EQ(first->capture.stamp_ns, t);
    EXPECT_EQ(stamp_ns(first->capture.stamp), t);
    EXPECT_EQ(first->capture.T_odom_body.translation().x(), 2.0);
    EXPECT_TRUE(first->capture.T_odom_body.rotation().isIdentity());
    EXPECT_FALSE(sync.cloud(cloud_message(t), now));
    EXPECT_FALSE(sync.odometry(odometry(t), now));
    const auto second = sync.cloud(cloud_message(t + 1), now);
    ASSERT_TRUE(second);
    EXPECT_EQ(second->capture.seq, first->capture.seq + 1);

    for (int i = 2; i <= 5; ++i) {
        EXPECT_FALSE(sync.cloud(cloud_message(t + i), now));
    }
    EXPECT_EQ(sync.stats().pending_cloud, 2u);
    EXPECT_FALSE(sync.odometry(odometry(t + 2), now));  // Its cloud was evicted.
    EXPECT_FALSE(sync.odometry(odometry(t + 3), now));
    EXPECT_FALSE(sync.odometry(odometry(t + 6), now));
    EXPECT_EQ(sync.stats().pending_odom, 2u);
    EXPECT_EQ(sync.stats().evicted, 3u);
    EXPECT_EQ(sync.stats().duplicate_or_old, 2u);

    auto invalid = odometry(t + 6);
    invalid.pose.pose.orientation.w = 0.0;
    EXPECT_FALSE(sync.odometry(invalid, now));
    invalid = odometry(t + 6);
    invalid.child_frame_id = "lidar";
    EXPECT_FALSE(sync.odometry(invalid, now));
    EXPECT_GT(sync.timeline().epoch, first->capture.epoch);
    EXPECT_EQ(sync.stats().pending_cloud, 0u);
    EXPECT_EQ(sync.stats().pending_odom, 0u);

    EXPECT_FALSE(sync.odometry(odometry(t + 5), now));
    const auto epoch = sync.timeline().epoch;
    EXPECT_FALSE(sync.odometry(odometry(t + 3), now));
    EXPECT_EQ(sync.timeline().epoch, epoch);
    const auto rewind = t - 2000000000;
    EXPECT_FALSE(sync.odometry(odometry(rewind), now));
    EXPECT_EQ(sync.timeline().epoch, epoch + 1);
    const auto restarted = sync.cloud(cloud_message(rewind), now);
    ASSERT_TRUE(restarted);
    EXPECT_GT(restarted->capture.seq, second->capture.seq);
    EXPECT_FALSE(is_fresh(first->capture, sync.timeline(), now, 2s));
    EXPECT_FALSE(is_fresh(restarted->capture, sync.timeline(), now + 2s + 1ns, 2s));
    EXPECT_FALSE(is_fresh(restarted->capture, {restarted->capture.epoch, rewind + 2000000001}, now, 2s));
}

TEST(FrameSync, ReadsFieldsAndSkipsNonfiniteAndZeroPoints) {
    auto msg = cloud_message(2, 4);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float zeros[3] = {0, 0, 0};
    std::memcpy(msg->data.data() + 2 * sizeof(float), &nan, sizeof(nan));
    std::memcpy(msg->data.data() + msg->point_step + sizeof(float), zeros, sizeof(zeros));
    const auto pts = read_body_cloud(*msg);
    ASSERT_TRUE(pts);
    ASSERT_EQ(pts->size(), 99u);
    EXPECT_EQ(pts->front().x, 4);
    EXPECT_EQ(pts->front().y, 2);
    EXPECT_EQ(pts->front().z, 3);
    EXPECT_EQ(pts->front().intensity, 0);
    msg->fields[0].offset = 19;
    EXPECT_FALSE(read_body_cloud(*msg));
    msg->fields[0].offset = 4;
    msg->data.pop_back();
    EXPECT_FALSE(read_body_cloud(*msg));
    EXPECT_EQ(stamp_ns(time_message(0)), 0);
}

Refinement refinement(const Eigen::Matrix4d &matrix) {
    Refinement out;
    out.called = true;
    out.result.ok = true;
    out.result.source = "icp";
    out.result.transform = matrix;
    out.result.fitness = 0.9;
    out.result.rmse = 0.1;
    return out;
}

TEST(Relocalizer, OnlyPassesFiniteIcpSolutionsWithinEachLimit) {
    fast_robust_icp::RelocOptions opts;
    opts.accept_fitness = 0.80;
    opts.accept_rmse = 0.25;
    const auto init = Eigen::Isometry3d::Identity();
    auto valid = refinement(init.matrix());
    valid.result.transform(0, 3) = 0.9;
    valid.result.transform(2, 3) = 0.9;
    valid.result.shift = std::hypot(0.9, 0.9);
    EXPECT_EQ(icp_rejection(valid, init, opts), nullptr);  // Separate XY and Z limits.
    valid.result.transform(1, 3) = 0.6;
    EXPECT_STREQ(icp_rejection(valid, init, opts), "ICP_QUALITY");
    valid = refinement(init.matrix());
    valid.result.shift_yaw_deg = 3.001;
    EXPECT_STREQ(icp_rejection(valid, init, opts), "ICP_QUALITY");
    valid = refinement(init.matrix());
    valid.result.fitness = 0.79999;
    EXPECT_STREQ(icp_rejection(valid, init, opts), "ICP_QUALITY");
    valid.result.fitness = 0.8;
    valid.result.rmse = 0.25001;
    EXPECT_STREQ(icp_rejection(valid, init, opts), "ICP_QUALITY");
    valid.result.rmse = 0.25;
    EXPECT_EQ(icp_rejection(valid, init, opts), nullptr);
    valid.result.rmse = std::numeric_limits<double>::quiet_NaN();
    EXPECT_STREQ(icp_rejection(valid, init, opts), "ICP_QUALITY");
    valid = refinement(init.matrix());
    valid.result.ok = false;
    EXPECT_STREQ(icp_rejection(valid, init, opts), "ICP_QUALITY");
    valid.result.source = "init";
    valid.result.ok = true;
    EXPECT_STREQ(icp_rejection(valid, init, opts), "ICP_FALLBACK");
    valid.called = false;
    EXPECT_STREQ(icp_rejection(valid, init, opts), "ICP_ERROR");
}

TEST(Relocalizer, RefinesRawBodyPointsToMapInSixDegreesOfFreedom) {
    char temp[] = "/tmp/btc-map-test.XXXXXX";
    const auto *root = mkdtemp(temp);
    ASSERT_NE(root, nullptr);
    const auto remove_dir = [](const char *dir) {
        std::error_code error;
        std::filesystem::remove_all(dir, error);
    };
    const std::unique_ptr<const char, decltype(remove_dir)> cleanup(root, remove_dir);
    const auto path = (std::filesystem::path(root) / "map.pcd").string();
    const auto expected = transform(Eigen::Vector3d(5, -3, 1), 0.24, 0.13, -0.31);
    Eigen::Matrix3Xd source(3, 3 * 20 * 20);
    pcl::PointCloud<pcl::PointXYZ> map;
    Eigen::Index i = 0;
    for (const auto axis : {0, 1, 2}) {
        for (int a = 1; a <= 20; ++a) {
            for (int b = 1; b <= 20; ++b) {
                Eigen::Vector3d p;
                p[axis] = -1;
                p[(axis + 1) % 3] = a * 0.16;
                p[(axis + 2) % 3] = b * 0.16;
                source.col(i++) = p;
                const Eigen::Vector3d mapped = expected * p;
                map.emplace_back(mapped.x(), mapped.y(), mapped.z());
            }
        }
    }
    ASSERT_EQ(pcl::io::savePCDFileBinary(path, map), 0);
    fast_robust_icp::RelocOptions opts;
    opts.registration.method = fast_robust_icp::Method::PPL;
    opts.voxel_leaf = 0.05;
    opts.accept_fitness = 0.8;
    opts.accept_rmse = 0.25;
    opts.verbose = false;
    opts.registration.verbose = false;
    fast_robust_icp::Relocalizer solver(opts);
    std::string error;
    EXPECT_FALSE(solver.load_map(path + ".missing.pcd", &error));
    EXPECT_FALSE(solver.map_ready());
    ASSERT_TRUE(solver.load_map(path, &error)) << error;

    const auto init = expected * transform(Eigen::Vector3d(0.08, -0.06, 0.04), 0.01, -0.008, 0.007);
    Refinement refined;
    refined.called = solver.relocalize(source, init.matrix(), &refined.result, &error);
    ASSERT_EQ(icp_rejection(refined, init, opts), nullptr) << error << ' ' << refined.result.note;
    const auto at_scan = transform(Eigen::Vector3d(-2, 1, 3), -0.2, 0.4, 0.1);
    Capture capture;
    capture.T_odom_body = at_scan;
    const auto pose = verified_pose(capture, refined.result);
    EXPECT_TRUE(pose.T_map_body.matrix().isApprox(expected.matrix(), 0.004));
    EXPECT_TRUE((pose.T_map_odom * at_scan).matrix().isApprox(pose.T_map_body.matrix(), 1e-12));
}

TEST(Consensus, AcceptsMotionRejectsOffsetDuplicatesAndExpiredVotes) {
    const auto D = transform(Eigen::Vector3d(5, -2, 1), 0.4, 0.2, 0.5);
    const auto now = Clock::now();
    const auto sample = [&](int i, double translation = 0, double yaw = 0) {
        const auto O = transform(Eigen::Vector3d(i, i * 3, 0.5), 0.3 * i, -0.1 * i, 0.2 * i);
        const auto P = D * O * transform(Eigen::Vector3d(translation, 0, 0), 0, 0, yaw);
        const auto stamp = std::int64_t{1000000000} * (i + 1);
        Capture capture{7, static_cast<std::uint64_t>(i), stamp, time_message(stamp), now + std::chrono::seconds(i), O};
        return verified_pose(capture, refinement(P.matrix()).result);
    };
    Consensus consensus(ConsensusOptions{});
    EXPECT_FALSE(consensus.add(sample(0)));
    EXPECT_FALSE(consensus.add(sample(0)));
    EXPECT_FALSE(consensus.add(sample(1)));
    EXPECT_TRUE(consensus.add(sample(2)));
    EXPECT_EQ(consensus.size(), 3u);
    consensus.reset();
    EXPECT_FALSE(consensus.add(sample(0)));
    EXPECT_FALSE(consensus.add(sample(1)));
    EXPECT_FALSE(consensus.add(sample(2, 1)));
    consensus.reset();
    EXPECT_FALSE(consensus.add(sample(0)));
    EXPECT_FALSE(consensus.add(sample(1)));
    EXPECT_FALSE(consensus.add(sample(2, 0, 0.174533)));
    consensus.reset();
    EXPECT_FALSE(consensus.add(sample(0)));
    EXPECT_FALSE(consensus.add(sample(1)));
    EXPECT_FALSE(consensus.add(sample(7)));
    consensus.expire({7, 8000000000}, now + 13s);
    EXPECT_EQ(consensus.size(), 0u);
}

TEST(Handoff, GatesOnEndpointAndOnlySendsOnce) {
    const auto now = Clock::now();
    Capture frame{1, 65536, 1500000000, time_message(1500000000), now, Eigen::Isometry3d::Identity()};
    Timeline current{1, frame.stamp_ns};
    Handoff live(false, 10s);
    live.waiting();
    EXPECT_FALSE(live.can_search());  // A generic observer is not counted as the prior endpoint.
    live.synchronized();
    EXPECT_EQ(live.state(), State::WaitInput);
    EXPECT_FALSE(live.try_send(frame, current, now, 2s));
    live.set_prior_ready(true);
    live.synchronized();
    live.verification(1, false);
    EXPECT_EQ(live.state(), State::Verifying);
    EXPECT_FALSE(live.try_send(frame, current, now, 2s));
    live.verification(3, true);
    live.set_prior_ready(false);
    EXPECT_FALSE(live.try_send(frame, current, now, 2s));
    live.set_prior_ready(true);
    live.synchronized();
    live.verification(3, true);
    EXPECT_FALSE(live.try_send(frame, {2, frame.stamp_ns}, now, 2s));
    EXPECT_FALSE(live.try_send(frame, current, now + 3s, 2s));
    ASSERT_TRUE(live.try_send(frame, current, now, 2s));
    EXPECT_FALSE(live.can_search());
    live.observe_localization(frame.stamp_ns - 1, frame.epoch, now + 1s);
    live.observe_localization(frame.stamp_ns, frame.epoch, now - 1s);
    EXPECT_EQ(live.state(), State::WaitHandoff);
    live.tick(now + 11s);
    EXPECT_EQ(live.state(), State::HandoffTimeout);
    EXPECT_FALSE(live.try_send(frame, current, now, 2s));
    live.observe_localization(frame.stamp_ns, frame.epoch, now + 12s);
    EXPECT_EQ(live.state(), State::Standby);
    Handoff manual_already_running(false, 10s);
    manual_already_running.waiting();
    manual_already_running.observe_localization(frame.stamp_ns, frame.epoch, now);
    EXPECT_EQ(manual_already_running.state(), State::Standby);
    EXPECT_FALSE(manual_already_running.sent());
    Handoff dry(true, 10s);
    dry.waiting();
    dry.synchronized();
    dry.verification(3, true);
    EXPECT_EQ(dry.state(), State::Ready);
    EXPECT_FALSE(dry.try_send(frame, current, now, 2s));
}

class Gate {
public:
    void block() {
        std::unique_lock lock(mutex_);
        entered_ = true;
        condition_.notify_all();
        condition_.wait(lock, [&] { return released_; });
    }
    bool entered() {
        std::unique_lock lock(mutex_);
        return condition_.wait_for(lock, 3s, [&] { return entered_; });
    }
    void release() {
        std::lock_guard lock(mutex_);
        released_ = true;
        condition_.notify_all();
    }
private:
    std::mutex mutex_;
    std::condition_variable condition_;
    bool entered_ = false;
    bool released_ = false;
};

struct ReleaseGate {
    Gate &gate;
    ~ReleaseGate() { gate.release(); }
};

template <typename Predicate>
bool wait_until(Predicate predicate) {
    const auto deadline = Clock::now() + 3s;
    do {
        if (predicate()) { return true; }
        std::this_thread::sleep_for(2ms);
    } while (Clock::now() < deadline);
    return false;
}

FramePtr work_frame(std::uint64_t seq, std::int64_t stamp, std::uint64_t epoch = 1, float id = 1) {
    const auto O = transform(Eigen::Vector3d(id, 0, 0), 0.1, 0.2, 0.3);
    return std::make_shared<Frame>(Frame{
        Capture{epoch, seq, stamp, time_message(stamp), Clock::now(), O}, cloud_message(stamp, id)});
}

TEST(Workers, ReplacesOnlyWaitingWorkAndKeepsOriginalFrame) {
    Gate running_btc;
    Gate next_btc;
    Gate running_icp;
    WorkerOptions opts;
    opts.max_age = 10s;
    opts.btc_period = 1ns;
    opts.icp_period = 1ns;
    const auto initial = [](double x) { return transform(Eigen::Vector3d(3 * x, 0, 0), 0.4, 0.2, 0.3); };
    std::vector<int> evaluated;
    std::vector<int> refined;
    constexpr auto stamp = std::int64_t{1234000000000};
    {
        RelocalizationWorkers workers(opts,
            [&](const auto &pts) {
                const auto x = pts->front().x;
                evaluated.push_back(x);
                if (x == 1) { running_btc.block(); }
                if (x == 3) { next_btc.block(); }
                return BtcQueryMatch{30, 0.9, initial(x)};
            },
            [&](const auto &pts, const auto &pose) {
                const auto x = pts(0, 0);
                EXPECT_TRUE(initial(x).matrix().isApprox(pose, 1e-12));
                refined.push_back(x);
                if (x == 1) { running_icp.block(); }
                return refinement(pose);
            }, {});
        const ReleaseGate resume_btc{running_btc};
        const ReleaseGate resume_next_btc{next_btc};
        const ReleaseGate resume_icp{running_icp};
        workers.update_timeline({1, stamp + 5}, true);
        workers.submit(work_frame(65535, stamp + 1, 1, 1));
        ASSERT_TRUE(running_btc.entered());
        workers.submit(work_frame(65536, stamp + 2, 1, 2));
        workers.submit(work_frame(65537, stamp + 3, 1, 3));
        EXPECT_TRUE(workers.stats().pending_btc);
        running_btc.release();
        ASSERT_TRUE(running_icp.entered());
        next_btc.release();
        ASSERT_TRUE(wait_until([&] { return workers.stats().hit_count == 2; }));
        workers.submit(work_frame(65538, stamp + 4, 1, 4));
        ASSERT_TRUE(wait_until([&] { return workers.stats().hit_count == 3; }));
        EXPECT_TRUE(workers.stats().pending_icp);
        running_icp.release();
        ASSERT_TRUE(wait_until([&] { return workers.stats().verified_count == 2; }));
        const auto result = workers.take_verified();
        ASSERT_TRUE(result);
        EXPECT_EQ(result->capture.seq, 65538u);
        EXPECT_EQ(result->capture.stamp_ns, stamp + 4);
        EXPECT_EQ(result->capture.T_odom_body.translation().x(), 4);
        EXPECT_EQ(result->T_map_body.translation().x(), 12);
        EXPECT_GE(workers.stats().dropped_replaced, 2u);
    }
    EXPECT_EQ(evaluated, (std::vector<int>{1, 3, 4}));
    EXPECT_EQ(refined, (std::vector<int>{1, 4}));
}

TEST(Workers, DropsStaleAndCancelledInFlightResults) {
    enum class Interrupt { SensorAge, WallAge, NewEpoch, Stop };
    for (const auto interrupt : {Interrupt::SensorAge, Interrupt::WallAge, Interrupt::NewEpoch, Interrupt::Stop}) {
        Gate in_flight;
        WorkerOptions opts;
        opts.max_age = interrupt == Interrupt::WallAge ? 500ms : 2s;
        const auto stamp = std::int64_t{1230000000000};
        std::mutex mutex;
        std::string rejection;
        RelocalizationWorkers workers(opts,
            [](const auto &) { return BtcQueryMatch{1, 0.9, Eigen::Isometry3d::Identity()}; },
            [&](const auto &, const auto &pose) {
                in_flight.block();
                return refinement(pose);
            }, [&](const auto &task) {
                if (task.icp) {
                    std::lock_guard lock(mutex);
                    rejection = task.rejection;
                }
            });
        const ReleaseGate resume{in_flight};
        workers.update_timeline({1, stamp}, true);
        workers.submit(work_frame(1, stamp));
        ASSERT_TRUE(in_flight.entered());
        switch (interrupt) {
            case Interrupt::SensorAge: workers.update_timeline({1, stamp + 3000000000}, true); break;
            case Interrupt::WallAge: std::this_thread::sleep_for(opts.max_age); break;
            case Interrupt::NewEpoch: workers.update_timeline({2, stamp}, true); break;
            case Interrupt::Stop: workers.request_stop(); break;
        }
        in_flight.release();
        ASSERT_TRUE(wait_until([&] {
            std::lock_guard lock(mutex);
            return !rejection.empty();
        }));
        {
            std::lock_guard lock(mutex);
            const bool stale = interrupt == Interrupt::SensorAge || interrupt == Interrupt::WallAge;
            EXPECT_EQ(rejection, stale ? "STALE" : "CANCELLED");
        }
        EXPECT_FALSE(workers.take_verified());
        EXPECT_EQ(workers.stats().verified_count, 0u);
    }
}

}  // namespace
