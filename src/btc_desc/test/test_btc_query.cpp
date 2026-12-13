#include "btc.h"

#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>

#include <unistd.h>

namespace {
using Cloud = pcl::PointCloud<pcl::PointXYZI>;

class TemporaryDirectory {
public:
    TemporaryDirectory() {
        char path[] = "/tmp/btc-query-test.XXXXXX";
        const auto *created = mkdtemp(path);
        if (!created) {
            throw std::runtime_error("mkdtemp failed");
        }
        root = created;
    }
    ~TemporaryDirectory() {
        std::error_code error;
        std::filesystem::remove_all(root, error);
    }
    std::filesystem::path root;
};

void add_point(Cloud &cloud, float x, float y, float z) {
    pcl::PointXYZI p;
    p.x = x;
    p.y = y;
    p.z = z;
    p.intensity = 0;
    cloud.push_back(p);
}

Cloud::Ptr scene() {
    Cloud::Ptr cloud(new Cloud);
    for (int x = 0; x <= 80; ++x) {
        for (int y = 0; y <= 64; ++y) {
            add_point(*cloud, x * 0.25f, y * 0.25f, 0.0f);
        }
    }
    for (const auto &corner : {std::pair<float, float>{2.4, 2.8}, {2.6, 8.8}, {8.4, 3.1}, {13.5, 4.5},
                                {6.6, 14.4}, {12.3, 12.3}, {17.4, 9.3}, {17.9, 13.8}}) {
        for (int band = 1; band <= 6; ++band) {
            add_point(*cloud, corner.first, corner.second, 0.1f * band);
        }
    }
    // Keep the synthetic input identical on the offline and online paths.
    cloud->erase(cloud->begin());
    return cloud;
}

ConfigSetting test_config() {
    ConfigSetting cfg;
    cfg.voxel_size_ = 1.0;
    cfg.voxel_init_num_ = 8;
    cfg.descriptor_min_len_ = 1;
    cfg.descriptor_max_len_ = 25;
    cfg.proj_image_resolution_ = 0.5;
    cfg.proj_dis_min_ = 0.05;
    cfg.proj_dis_max_ = 0.85;
    cfg.proj_image_high_inc_ = 0.1;
    cfg.summary_min_thre_ = 3;
    cfg.non_max_suppression_radius_ = 0.75;
    cfg.icp_threshold_ = 0.20;
    return cfg;
}

std::size_t descriptor_count(const BtcDescManager &manager) {
    std::size_t count = 0;
    for (const auto &entry : manager.data_base_) {
        count += entry.second.size();
    }
    return count;
}

TEST(BtcQuery, TailFrameRepeatableAndReadOnly) {
    TemporaryDirectory dir;
    const auto db = (dir.root / "lab.bin").string();
    auto cfg = test_config();
    BtcDescManager builder(cfg);
    const auto input = scene();
    std::vector<BTC> descriptors;
    builder.GenerateBtcDescs(Cloud::Ptr(new Cloud), 0, descriptors);
    builder.GenerateBtcDescs(input, 1, descriptors);
    ASSERT_GT(descriptors.size(), 5u);
    builder.AddBtcDescs(descriptors);
    ASSERT_TRUE(builder.SaveBtcDatabase(db));

    BtcDescManager online(cfg);
    ASSERT_TRUE(online.LoadBtcDatabase(db, true));
    ASSERT_EQ(online.plane_cloud_vec_.size(), 2u);
    const auto resident = descriptor_count(online);
    const auto history = online.history_binary_list_.size();
    const auto planes = online.plane_cloud_vec_.back().get();
    BtcDescManager offline(cfg);
    ASSERT_TRUE(offline.LoadBtcDatabase(db));
    offline.config_setting_.skip_near_num_ = 0;
    offline.GenerateBtcDescs(input, 2, descriptors);
    std::pair<int, double> old_match;
    std::pair<Eigen::Vector3d, Eigen::Matrix3d> old_pose;
    std::vector<std::pair<BTC, BTC>> pairs;
    offline.SearchLoop(descriptors, old_match, old_pose, pairs);
    ASSERT_EQ(old_match.first, 1);

    Cloud::Ptr sparse(new Cloud);
    add_point(*sparse, 1, 0, 0);
    add_point(*sparse, 2, 1, 1);
    Cloud::Ptr invalid(new Cloud);
    add_point(*invalid, 0, 0, 0);
    add_point(*invalid, std::numeric_limits<float>::quiet_NaN(), 1, 0);
    for (int i = 0; i < 15; ++i) {
        const auto match = online.QueryOne(input);
        ASSERT_TRUE(match);
        EXPECT_EQ(match->candidate_id, old_match.first);
        EXPECT_DOUBLE_EQ(match->score, old_match.second);
        EXPECT_TRUE(match->T_map_query.translation().isApprox(old_pose.first, 1e-10));
        EXPECT_TRUE(match->T_map_query.linear().isApprox(old_pose.second, 1e-10));
        EXPECT_TRUE(match->T_map_query.matrix().isApprox(Eigen::Matrix4d::Identity(), 1e-7));
        EXPECT_FALSE(online.QueryOne(invalid));
        EXPECT_FALSE(online.QueryOne(sparse));
        EXPECT_FALSE(online.QueryOne({}));
    }
    EXPECT_EQ(online.plane_cloud_vec_.size(), 2u);
    EXPECT_EQ(online.plane_cloud_vec_.back().get(), planes);
    EXPECT_EQ(descriptor_count(online), resident);
    EXPECT_EQ(online.history_binary_list_.size(), history);
}

TEST(BtcQuery, RejectsMissingLegacyAndDamagedResources) {
    TemporaryDirectory dir;
    auto cfg = test_config();
    const auto path = (dir.root / "bad.bin").string();
    BtcDescManager manager(cfg);
    EXPECT_FALSE(manager.LoadBtcDatabase(path, true));

    {
        std::ofstream out(path, std::ios::binary);
        out.write("BTCDBDB2", 8);
        const std::uint32_t huge = kMaxBtcDatabaseFrames + 1;
        out.write(reinterpret_cast<const char *>(&huge), sizeof(huge));
    }
    EXPECT_FALSE(manager.LoadBtcDatabase(path, true));
    {
        std::ofstream out(path, std::ios::binary | std::ios::trunc);
        out.write("BTCDBDB2", 8);
        const std::uint32_t frames = 1;
        const std::uint16_t id = 2;
        out.write(reinterpret_cast<const char *>(&frames), sizeof(frames));
        out.write(reinterpret_cast<const char *>(&id), sizeof(id));
    }
    EXPECT_FALSE(manager.LoadBtcDatabase(path, true));
    {
        std::ofstream out(path, std::ios::binary | std::ios::trunc);
        out.write("BTCDBDB2", 8);
        const std::uint32_t frames = 1;
        const std::uint16_t id = 0;
        out.write(reinterpret_cast<const char *>(&frames), sizeof(frames));
        out.write(reinterpret_cast<const char *>(&id), sizeof(id));
    }
    EXPECT_FALSE(manager.LoadBtcDatabase(path, true));

    // A valid legacy header still opens with the offline API.
    ASSERT_TRUE(manager.SaveBtcDatabase(path));
    EXPECT_TRUE(manager.LoadBtcDatabase(path));
    EXPECT_FALSE(manager.LoadBtcDatabase(path, true));

    std::vector<BTC> descriptors;
    manager.GenerateBtcDescs(scene(), 0, descriptors);
    ASSERT_TRUE(manager.SaveBtcDatabase(path));
    EXPECT_FALSE(manager.LoadBtcDatabase(path, true));  // V2 without stored descriptors.

    const auto yaml = (dir.root / "invalid.yaml").string();
    EXPECT_THROW(load_config_setting(yaml, cfg, true), std::exception);
    std::ofstream(yaml) << "%YAML:1.0\nvoxel_size: 0\n";
    EXPECT_THROW(load_config_setting(yaml, cfg, true), std::exception);
}

TEST(BtcQuery, RejectsNonRigidTransforms) {
    Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
    EXPECT_TRUE(is_rigid_transform(matrix));
    matrix(2, 2) = -1;
    EXPECT_FALSE(is_rigid_transform(matrix));
    matrix(2, 2) = 1.02;
    EXPECT_FALSE(is_rigid_transform(matrix));
    matrix(2, 2) = 1;
    matrix(3, 3) = 0;
    EXPECT_FALSE(is_rigid_transform(matrix));
    matrix(3, 3) = 1;
    matrix(1, 3) = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(is_rigid_transform(matrix));
}
}  // namespace
