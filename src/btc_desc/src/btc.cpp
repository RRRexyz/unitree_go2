#include "btc.h"

#include <algorithm>
#include <cstring>
#include <limits>
#include <numeric>
#include <stdexcept>

#include <pcl/common/point_tests.h>

#include <ceres/version.h>
#include <rclcpp/rclcpp.hpp>

// Ceres >= 2.1 replaced LocalParameterization with Manifold.
// Keep the code buildable against both the old (e.g. 1.14) and new APIs.
#if CERES_VERSION_MAJOR > 2 || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 1)
#define BTC_CERES_HAS_MANIFOLD 1
#else
#define BTC_CERES_HAS_MANIFOLD 0
#endif

namespace {
// 这些库函数拿不到节点句柄，统一用一个包级 logger，日志名固定为 btc_desc。
rclcpp::Logger &btc_logger() {
    static rclcpp::Logger logger = rclcpp::get_logger("btc_desc");
    return logger;
}
void validate_config(const cv::FileStorage &settings) {
    const auto number = [&settings](const char *name, bool integer = false) {
        const auto   node  = settings[name];
        const double value = node.real();
        if ((integer ? !node.isInt() : !(node.isInt() || node.isReal())) || !std::isfinite(value) ||
            std::abs(value) > std::numeric_limits<float>::max()) {
            throw std::invalid_argument(std::string("无效的 BTC 参数 ") + name);
        }
        return value;
    };
    for (const auto *name : {"useful_corner_num", "voxel_init_num", "proj_plane_num", "candidate_num"}) {
        if (number(name, true) < 1) {
            throw std::invalid_argument(std::string("BTC 参数必须为正 ") + name);
        }
    }
    for (const auto *name : {"plane_detection_thre",
                             "plane_merge_normal_thre",
                             "plane_merge_dis_thre",
                             "voxel_size",
                             "proj_image_resolution",
                             "proj_image_high_inc",
                             "descriptor_min_len",
                             "descriptor_max_len",
                             "max_constrait_dis",
                             "triangle_resolution",
                             "dis_threshold",
                             "normal_threshold",
                             "rough_dis_threshold"}) {
        if (static_cast<float>(number(name)) <= 0) {
            throw std::invalid_argument(std::string("BTC 参数必须为正 ") + name);
        }
    }
    for (const auto *name : {"icp_threshold", "similarity_threshold"}) {
        const double value = number(name);
        if (value < 0 || value > 1) {
            throw std::invalid_argument(std::string("BTC 参数超出 [0,1] ") + name);
        }
    }
    const double neighbors = number("descriptor_near_num", true);
    const double filter    = number("line_filter_enable", true);
    const double bins      = (static_cast<float>(number("proj_dis_max")) - static_cast<float>(number("proj_dis_min"))) /
                        static_cast<float>(number("proj_image_high_inc"));
    const double summary = number("summary_min_thre");
    if (number("skip_near_num", true) < 0 || neighbors < 3 || neighbors >= std::numeric_limits<int>::max() ||
        filter < 0 || filter > 1 || bins < 1 || bins >= 256 || summary < 1 || summary >= 256 ||
        number("descriptor_min_len") >= number("descriptor_max_len") ||
        number("descriptor_max_len") / number("triangle_resolution") >= std::numeric_limits<int>::max() - 2.0 ||
        number("descriptor_max_len") >= 1e6) {
        throw std::invalid_argument("BTC 邻居、投影或三角形参数超出有效范围");
    }
}

bool valid_query_point(const pcl::PointXYZI &point) {
    return pcl::isFinite(point) && (point.x != 0 || point.y != 0 || point.z != 0);
}
}  // namespace

bool is_rigid_transform(const Eigen::Matrix4d &transform) {
    constexpr double tolerance = 1e-5;
    const auto       rotation  = transform.topLeftCorner<3, 3>();
    return transform.allFinite() && transform.row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), tolerance) &&
           (rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), tolerance) &&
           std::abs(rotation.determinant() - 1.0) <= tolerance;
}

void load_config_setting(const std::string &config_file, ConfigSetting &config_setting, bool validate) {
    cv::FileStorage fSettings(config_file, cv::FileStorage::READ);
    if (!fSettings.isOpened()) {
        if (validate) {
            throw std::invalid_argument("无法打开 BTC 配置 " + config_file);
        }
        std::cerr << "Failed to open settings file at: " << config_file << std::endl;
        exit(-1);
    }

    if (validate) {
        validate_config(fSettings);
    }

    // for binary descriptor
    config_setting.useful_corner_num_       = fSettings["useful_corner_num"];
    config_setting.plane_merge_normal_thre_ = fSettings["plane_merge_normal_thre"];
    config_setting.plane_merge_dis_thre_    = fSettings["plane_merge_dis_thre"];
    config_setting.plane_detection_thre_    = fSettings["plane_detection_thre"];
    config_setting.voxel_size_              = fSettings["voxel_size"];
    config_setting.voxel_init_num_          = fSettings["voxel_init_num"];
    config_setting.proj_plane_num_          = fSettings["proj_plane_num"];
    config_setting.proj_image_resolution_   = fSettings["proj_image_resolution"];
    config_setting.proj_image_high_inc_     = fSettings["proj_image_high_inc"];
    config_setting.proj_dis_min_            = fSettings["proj_dis_min"];
    config_setting.proj_dis_max_            = fSettings["proj_dis_max"];
    config_setting.summary_min_thre_        = fSettings["summary_min_thre"];
    config_setting.line_filter_enable_      = fSettings["line_filter_enable"];

    // std descriptor
    config_setting.descriptor_near_num_        = fSettings["descriptor_near_num"];
    config_setting.descriptor_min_len_         = fSettings["descriptor_min_len"];
    config_setting.descriptor_max_len_         = fSettings["descriptor_max_len"];
    config_setting.non_max_suppression_radius_ = fSettings["max_constrait_dis"];
    config_setting.std_side_resolution_        = fSettings["triangle_resolution"];

    // candidate search
    config_setting.skip_near_num_        = fSettings["skip_near_num"];
    config_setting.candidate_num_        = fSettings["candidate_num"];
    config_setting.rough_dis_threshold_  = fSettings["rough_dis_threshold"];
    config_setting.similarity_threshold_ = fSettings["similarity_threshold"];
    config_setting.icp_threshold_        = fSettings["icp_threshold"];
    config_setting.normal_threshold_     = fSettings["normal_threshold"];
    config_setting.dis_threshold_        = fSettings["dis_threshold"];

    std::cout << "Sucessfully load config file:" << config_file << std::endl;
}

void down_sampling_voxel(pcl::PointCloud<pcl::PointXYZI> &pl_feat, double voxel_size) {
    int intensity = rand() % 255;
    if (voxel_size < 0.01) {
        return;
    }
    std::unordered_map<VOXEL_LOC, M_POINT> voxel_map;
    uint                                   plsize = pl_feat.size();

    for (uint i = 0; i < plsize; i++) {
        pcl::PointXYZI &p_c = pl_feat[i];
        float           loc_xyz[3];
        for (int j = 0; j < 3; j++) {
            loc_xyz[j] = p_c.data[j] / voxel_size;
            if (loc_xyz[j] < 0) {
                loc_xyz[j] -= 1.0;
            }
        }

        VOXEL_LOC position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
        auto      iter = voxel_map.find(position);
        if (iter != voxel_map.end()) {
            iter->second.xyz[0] += p_c.x;
            iter->second.xyz[1] += p_c.y;
            iter->second.xyz[2] += p_c.z;
            iter->second.intensity += p_c.intensity;
            iter->second.count++;
        } else {
            M_POINT anp;
            anp.xyz[0]          = p_c.x;
            anp.xyz[1]          = p_c.y;
            anp.xyz[2]          = p_c.z;
            anp.intensity       = p_c.intensity;
            anp.count           = 1;
            voxel_map[position] = anp;
        }
    }
    plsize = voxel_map.size();
    pl_feat.clear();
    pl_feat.resize(plsize);

    uint i = 0;
    for (auto iter = voxel_map.begin(); iter != voxel_map.end(); ++iter) {
        pl_feat[i].x         = iter->second.xyz[0] / iter->second.count;
        pl_feat[i].y         = iter->second.xyz[1] / iter->second.count;
        pl_feat[i].z         = iter->second.xyz[2] / iter->second.count;
        pl_feat[i].intensity = iter->second.intensity / iter->second.count;
        i++;
    }
}
double binary_similarity(const BinaryDescriptor &b1, const BinaryDescriptor &b2) {
    const int summary = b1.summary_ + b2.summary_;
    if (summary == 0 || b1.occupy_array_.size() != b2.occupy_array_.size()) {
        return 0;
    }
    double dis = 0;
    for (size_t i = 0; i < b1.occupy_array_.size(); i++) {
        // to be debug hanming distance
        if (b1.occupy_array_[i] == true && b2.occupy_array_[i] == true) {
            dis += 1;
        }
    }
    return 2 * dis / summary;
}

bool binary_greater_sort(BinaryDescriptor a, BinaryDescriptor b) {
    return (a.summary_ > b.summary_);
}

bool plane_greater_sort(std::shared_ptr<Plane> plane1, std::shared_ptr<Plane> plane2) {
    return plane1->points_size_ > plane2->points_size_;
}

void OctoTree::init_octo_tree() {
    if (voxel_points_.size() > config_setting_.voxel_init_num_) {
        init_plane();
    }
}

void OctoTree::init_plane() {
    plane_ptr_->covariance_  = Eigen::Matrix3d::Zero();
    plane_ptr_->center_      = Eigen::Vector3d::Zero();
    plane_ptr_->normal_      = Eigen::Vector3d::Zero();
    plane_ptr_->points_size_ = voxel_points_.size();
    plane_ptr_->radius_      = 0;
    for (auto pi : voxel_points_) {
        plane_ptr_->covariance_ += pi * pi.transpose();
        plane_ptr_->center_ += pi;
    }
    plane_ptr_->center_ = plane_ptr_->center_ / plane_ptr_->points_size_;
    plane_ptr_->covariance_ =
        plane_ptr_->covariance_ / plane_ptr_->points_size_ - plane_ptr_->center_ * plane_ptr_->center_.transpose();
    Eigen::EigenSolver<Eigen::Matrix3d> es(plane_ptr_->covariance_);
    Eigen::Matrix3cd                    evecs = es.eigenvectors();
    Eigen::Vector3cd                    evals = es.eigenvalues();
    Eigen::Vector3d                     evalsReal;
    evalsReal = evals.real();
    Eigen::Matrix3d::Index evalsMin, evalsMax;
    evalsReal.rowwise().sum().minCoeff(&evalsMin);
    evalsReal.rowwise().sum().maxCoeff(&evalsMax);
    int evalsMid = 3 - evalsMin - evalsMax;
    if (evalsReal(evalsMin) < config_setting_.plane_detection_thre_) {
        plane_ptr_->normal_ << evecs.real()(0, evalsMin), evecs.real()(1, evalsMin), evecs.real()(2, evalsMin);
        plane_ptr_->min_eigen_value_ = evalsReal(evalsMin);
        plane_ptr_->radius_          = sqrt(evalsReal(evalsMax));
        plane_ptr_->is_plane_        = true;

        plane_ptr_->d_ =
            -(plane_ptr_->normal_(0) * plane_ptr_->center_(0) + plane_ptr_->normal_(1) * plane_ptr_->center_(1) +
              plane_ptr_->normal_(2) * plane_ptr_->center_(2));
        plane_ptr_->p_center_.x        = plane_ptr_->center_(0);
        plane_ptr_->p_center_.y        = plane_ptr_->center_(1);
        plane_ptr_->p_center_.z        = plane_ptr_->center_(2);
        plane_ptr_->p_center_.normal_x = plane_ptr_->normal_(0);
        plane_ptr_->p_center_.normal_y = plane_ptr_->normal_(1);
        plane_ptr_->p_center_.normal_z = plane_ptr_->normal_(2);
    } else {
        plane_ptr_->is_plane_ = false;
    }
}

double calc_triangle_dis(const std::vector<std::pair<BTC, BTC>> &match_std_list) {
    double mean_triangle_dis = 0;
    for (auto var : match_std_list) {
        mean_triangle_dis += (var.first.triangle_ - var.second.triangle_).norm() / var.first.triangle_.norm();
    }
    if (match_std_list.size() > 0) {
        mean_triangle_dis = mean_triangle_dis / match_std_list.size();
    } else {
        mean_triangle_dis = -1;
    }
    return mean_triangle_dis;
}

double calc_binary_similaity(const std::vector<std::pair<BTC, BTC>> &match_std_list) {
    double mean_binary_similarity = 0;
    for (auto var : match_std_list) {
        mean_binary_similarity += (binary_similarity(var.first.binary_A_, var.second.binary_A_) +
                                   binary_similarity(var.first.binary_B_, var.second.binary_B_) +
                                   binary_similarity(var.first.binary_C_, var.second.binary_C_)) /
                                  3;
    }
    if (match_std_list.size() > 0) {
        mean_binary_similarity = mean_binary_similarity / match_std_list.size();
    } else {
        mean_binary_similarity = -1;
    }
    return mean_binary_similarity;
}

BtcDescManager::FrameFeatures BtcDescManager::extract_frame(const Cloud::ConstPtr &input_cloud,
                                                            int                    frame_id,
                                                            bool                   online) const {
    FrameFeatures features;
    if (!input_cloud || input_cloud->empty()) {
        return features;
    }

    VoxelMap voxel_map;
    init_voxel_map(input_cloud, voxel_map);
    get_plane(voxel_map, features.planes);
    if (online && features.planes->empty()) {
        return features;
    }
    if (print_debug_info_) {
        std::cout << "[Description] planes size:" << features.planes->size() << std::endl;
    }

    std::vector<std::shared_ptr<Plane>> project_planes;
    std::vector<std::shared_ptr<Plane>> merged_planes;
    get_project_plane(voxel_map, project_planes);
    if (project_planes.empty()) {
        auto plane     = std::make_shared<Plane>();
        plane->normal_ = Eigen::Vector3d::UnitZ();
        plane->center_ = input_cloud->front().getVector3fMap().cast<double>();
        merged_planes.push_back(std::move(plane));
    } else {
        std::sort(project_planes.begin(), project_planes.end(), plane_greater_sort);
        merge_plane(project_planes, merged_planes);
        std::sort(merged_planes.begin(), merged_planes.end(), plane_greater_sort);
    }

    binary_extractor(merged_planes, input_cloud, features.binary, online);
    generate_btc(features.binary, frame_id, features.btcs);
    if (print_debug_info_) {
        std::cout << "[Description] binary size:" << features.binary.size() << std::endl;
        std::cout << "[Description] btcs size:" << features.btcs.size() << std::endl;
    }
    return features;
}

void BtcDescManager::GenerateBtcDescs(const Cloud::Ptr &input_cloud, const int frame_id, std::vector<BTC> &btcs_vec) {
    auto features = extract_frame(input_cloud, frame_id, false);
    plane_cloud_vec_.push_back(std::move(features.planes));
    history_binary_list_.push_back(std::move(features.binary));
    btcs_vec = std::move(features.btcs);
}

void BtcDescManager::SearchLoop(const std::vector<BTC> &btcs,
                                std::pair<int, double> &result,
                                LoopTransform          &transform,
                                MatchPairs             &pairs) {
    if (btcs.empty()) {
        RCLCPP_ERROR_STREAM(btc_logger(), "No STDescs!");
    }
    search(btcs,
           plane_cloud_vec_.empty() ? PlaneCloud::ConstPtr{} : plane_cloud_vec_.back(),
           config_setting_.skip_near_num_,
           result,
           transform,
           pairs);
}

std::optional<BtcQueryMatch> BtcDescManager::QueryOne(const Cloud::ConstPtr &input_cloud) const {
    const auto frame_count = plane_cloud_vec_.size();
    if (!input_cloud || input_cloud->empty() || data_base_.empty() || frame_count == 0 ||
        frame_count > kMaxBtcDatabaseFrames) {
        return std::nullopt;
    }
    Cloud::ConstPtr cloud = input_cloud;
    if (!std::all_of(cloud->begin(), cloud->end(), valid_query_point)) {
        Cloud::Ptr filtered(new Cloud);
        filtered->reserve(cloud->size());
        std::copy_if(cloud->begin(), cloud->end(), std::back_inserter(filtered->points), valid_query_point);
        filtered->width  = filtered->size();
        filtered->height = 1;
        cloud            = std::move(filtered);
    }

    const auto             features = extract_frame(cloud, static_cast<int>(frame_count), true);
    std::pair<int, double> result;
    LoopTransform          transform;
    MatchPairs             pairs;
    search(features.btcs, features.planes, 0, result, transform, pairs);
    if (result.first < 0 || !std::isfinite(result.second)) {
        return std::nullopt;
    }
    BtcQueryMatch match{result.first, result.second, Eigen::Isometry3d::Identity()};
    match.T_map_query.linear()      = transform.second;
    match.T_map_query.translation() = transform.first;
    if (!is_rigid_transform(match.T_map_query.matrix())) {
        return std::nullopt;
    }
    return match;
}

void BtcDescManager::search(const std::vector<BTC>     &btcs,
                            const PlaneCloud::ConstPtr &query_planes,
                            int                         skip_near,
                            std::pair<int, double>     &result,
                            LoopTransform              &transform,
                            MatchPairs                 &pairs) const {
    result = {-1, 0};
    if (btcs.empty() || !query_planes || query_planes->empty()) {
        return;
    }

    std::vector<BTCMatchList> candidates;
    candidate_selector(btcs, skip_near, candidates);
    double best_score = 0;
    for (const auto &candidate : candidates) {
        double        score = -1;
        LoopTransform pose;
        MatchPairs    verified;
        candidate_verify(candidate, query_planes, score, pose, verified);
        if (print_debug_info_) {
            std::cout << "[Retreival] try frame:" << candidate.match_id_.second
                      << ", rough size:" << candidate.match_list_.size() << ", score:" << score << std::endl;
        }
        if (score > best_score) {
            best_score = score;
            if (score > config_setting_.icp_threshold_) {
                result    = {candidate.match_id_.second, score};
                transform = pose;
                pairs     = std::move(verified);
            }
        }
    }
    if (print_debug_info_) {
        std::cout << "[Retreival] best candidate:" << result.first << ", score:" << best_score << std::endl;
    }
}

void BtcDescManager::AddBtcDescs(const std::vector<BTC> &btcs_vec) {
    // update frame id
    for (auto single_std : btcs_vec) {
        // calculate the position of single std
        BTC_LOC position;
        position.x = (int)(single_std.triangle_[0] + 0.5);
        position.y = (int)(single_std.triangle_[1] + 0.5);
        position.z = (int)(single_std.triangle_[2] + 0.5);
        auto iter  = data_base_.find(position);
        if (iter != data_base_.end()) {
            data_base_[position].push_back(single_std);
        } else {
            std::vector<BTC> descriptor_vec;
            descriptor_vec.push_back(single_std);
            data_base_[position] = descriptor_vec;
        }
    }
    return;
}

namespace {
// Binary layout of the descriptor database (little endian, raw object bytes):
//   magic[8] "BTCDBDB1" + uint32 frame number + per frame: uint16 frame id +
//      uint32 descriptor number + descriptors (legacy, descriptors only)
//   magic[8] "BTCDBDB2" + uint32 frame number + per frame: uint16 frame id +
//      uint32 plane number + planes + uint32 descriptor number + descriptors
//   per plane point: 6 x float (x, y, z, normal_x, normal_y, normal_z)
//   per descriptor: triangle_(3 x double) + center_(3 x double) + A/B/C binaries
//   per binary: location_(3 x double) + uint32 array length + packed bit array + summary_(1B)
const char             kBtcDbMagicV1[8] = {'B', 'T', 'C', 'D', 'B', 'D', 'B', '1'};
const char             kBtcDbMagicV2[8] = {'B', 'T', 'C', 'D', 'B', 'D', 'B', '2'};
constexpr unsigned int kMaxOccupyNum    = 100000;   // reject corrupted files
constexpr unsigned int kMaxBtcPerFrame  = 1000000;  // reject corrupted files
constexpr unsigned int kMaxPlaneNum     = 1000000;  // reject corrupted files

void save_binary_descriptor(std::ofstream &out, const BinaryDescriptor &binary) {
    out.write(reinterpret_cast<const char *>(binary.location_.data()), 3 * sizeof(double));
    const unsigned int occupy_num = static_cast<unsigned int>(binary.occupy_array_.size());
    out.write(reinterpret_cast<const char *>(&occupy_num), sizeof(occupy_num));
    // std::vector<bool> does not expose its storage, pack the bits by hand
    std::vector<unsigned char> occupy_bits((occupy_num + 7) / 8, 0);
    for (unsigned int i = 0; i < occupy_num; ++i) {
        if (binary.occupy_array_[i]) {
            occupy_bits[i / 8] |= static_cast<unsigned char>(1u << (i % 8));
        }
    }
    out.write(reinterpret_cast<const char *>(occupy_bits.data()), occupy_bits.size());
    out.write(reinterpret_cast<const char *>(&binary.summary_), sizeof(binary.summary_));
}

bool load_binary_descriptor(std::ifstream &in, BinaryDescriptor &binary) {
    in.read(reinterpret_cast<char *>(binary.location_.data()), 3 * sizeof(double));
    unsigned int occupy_num = 0;
    in.read(reinterpret_cast<char *>(&occupy_num), sizeof(occupy_num));
    if (!in || occupy_num > kMaxOccupyNum || !binary.location_.allFinite()) {
        return false;
    }
    std::vector<unsigned char> occupy_bits((occupy_num + 7) / 8, 0);
    in.read(reinterpret_cast<char *>(occupy_bits.data()), occupy_bits.size());
    in.read(reinterpret_cast<char *>(&binary.summary_), sizeof(binary.summary_));
    if (!in) {
        return false;
    }
    binary.occupy_array_.resize(occupy_num);
    for (unsigned int i = 0; i < occupy_num; ++i) {
        binary.occupy_array_[i] = ((occupy_bits[i / 8] >> (i % 8)) & 1u) != 0;
    }
    return true;
}

void save_btc(std::ofstream &out, const BTC &single_std) {
    out.write(reinterpret_cast<const char *>(single_std.triangle_.data()), 3 * sizeof(double));
    out.write(reinterpret_cast<const char *>(single_std.center_.data()), 3 * sizeof(double));
    save_binary_descriptor(out, single_std.binary_A_);
    save_binary_descriptor(out, single_std.binary_B_);
    save_binary_descriptor(out, single_std.binary_C_);
}

bool load_btc(std::ifstream &in, unsigned short frame_id, BTC &single_std) {
    in.read(reinterpret_cast<char *>(single_std.triangle_.data()), 3 * sizeof(double));
    in.read(reinterpret_cast<char *>(single_std.center_.data()), 3 * sizeof(double));
    if (!in || !single_std.triangle_.allFinite() || !single_std.center_.allFinite() ||
        (single_std.triangle_.array() < 0).any() ||
        (single_std.triangle_.array() >= std::numeric_limits<int>::max() - 2.0).any() ||
        !load_binary_descriptor(in, single_std.binary_A_) || !load_binary_descriptor(in, single_std.binary_B_) ||
        !load_binary_descriptor(in, single_std.binary_C_)) {
        return false;
    }
    single_std.frame_number_ = frame_id;
    // angle_ is unused and does not appear in the DB format.
    single_std.angle_.setZero();
    return true;
}

void save_plane_cloud(std::ofstream &out, const pcl::PointCloud<pcl::PointXYZINormal> &plane_cloud) {
    const unsigned int plane_num = static_cast<unsigned int>(plane_cloud.size());
    out.write(reinterpret_cast<const char *>(&plane_num), sizeof(plane_num));
    for (const auto &plane_point : plane_cloud.points) {
        // curvature is not used by the verification, only position and normal are
        const float values[6] = {plane_point.x,
                                 plane_point.y,
                                 plane_point.z,
                                 plane_point.normal_x,
                                 plane_point.normal_y,
                                 plane_point.normal_z};
        out.write(reinterpret_cast<const char *>(values), sizeof(values));
    }
}

bool load_plane_cloud(std::ifstream &in, pcl::PointCloud<pcl::PointXYZINormal> &plane_cloud) {
    unsigned int plane_num = 0;
    in.read(reinterpret_cast<char *>(&plane_num), sizeof(plane_num));
    if (!in || plane_num > kMaxPlaneNum) {
        return false;
    }
    plane_cloud.clear();
    plane_cloud.reserve(plane_num);
    for (unsigned int i = 0; i < plane_num; ++i) {
        float values[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        in.read(reinterpret_cast<char *>(values), sizeof(values));
        if (!in ||
            !std::all_of(std::begin(values), std::end(values), [](float value) { return std::isfinite(value); })) {
            return false;
        }
        pcl::PointXYZINormal plane_point;
        plane_point.x         = values[0];
        plane_point.y         = values[1];
        plane_point.z         = values[2];
        plane_point.normal_x  = values[3];
        plane_point.normal_y  = values[4];
        plane_point.normal_z  = values[5];
        plane_point.curvature = 0.0f;
        plane_cloud.push_back(plane_point);
    }
    return true;
}
}  // namespace

bool BtcDescManager::SaveBtcDatabase(const std::string &file) {
    // data_base_ is a hash table, group the descriptors by frame before writing
    std::map<unsigned short, std::vector<BTC>> frame_map;
    for (const auto &position_pair : data_base_) {
        for (const auto &single_std : position_pair.second) {
            frame_map[single_std.frame_number_].push_back(single_std);
        }
    }

    // frame_number_ doubles as the index of plane_cloud_vec_, so the frame count
    // has to cover both the descriptors and the plane clouds
    unsigned int frame_num = static_cast<unsigned int>(plane_cloud_vec_.size());
    if (!frame_map.empty()) {
        frame_num = std::max(frame_num, static_cast<unsigned int>(frame_map.rbegin()->first) + 1);
    }
    // BTC stores the frame number as an unsigned short
    if (frame_num > 0xFFFFu) {
        RCLCPP_ERROR_STREAM(btc_logger(), "Too many frames for a descriptor database:" << frame_num);
        return false;
    }

    std::ofstream out(file, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) {
        RCLCPP_ERROR_STREAM(btc_logger(), "Can not open descriptor database for writing:" << file);
        return false;
    }
    if (plane_cloud_vec_.empty()) {
        // without plane clouds only the legacy descriptor format can be written
        out.write(kBtcDbMagicV1, sizeof(kBtcDbMagicV1));
        const unsigned int desc_frame_num = static_cast<unsigned int>(frame_map.size());
        out.write(reinterpret_cast<const char *>(&desc_frame_num), sizeof(desc_frame_num));
        for (const auto &frame_pair : frame_map) {
            const unsigned short frame_id = frame_pair.first;
            const unsigned int   btc_num  = static_cast<unsigned int>(frame_pair.second.size());
            out.write(reinterpret_cast<const char *>(&frame_id), sizeof(frame_id));
            out.write(reinterpret_cast<const char *>(&btc_num), sizeof(btc_num));
            for (const auto &single_std : frame_pair.second) {
                save_btc(out, single_std);
            }
        }
    } else {
        out.write(kBtcDbMagicV2, sizeof(kBtcDbMagicV2));
        out.write(reinterpret_cast<const char *>(&frame_num), sizeof(frame_num));
        for (unsigned int i = 0; i < frame_num; ++i) {
            const unsigned short frame_id = static_cast<unsigned short>(i);
            out.write(reinterpret_cast<const char *>(&frame_id), sizeof(frame_id));
            if (frame_id < plane_cloud_vec_.size()) {
                save_plane_cloud(out, *plane_cloud_vec_[frame_id]);
            } else {
                save_plane_cloud(out, pcl::PointCloud<pcl::PointXYZINormal>());
            }
            const auto         frame_iter = frame_map.find(frame_id);
            const unsigned int btc_num =
                frame_iter == frame_map.end() ? 0 : static_cast<unsigned int>(frame_iter->second.size());
            out.write(reinterpret_cast<const char *>(&btc_num), sizeof(btc_num));
            if (frame_iter != frame_map.end()) {
                for (const auto &single_std : frame_iter->second) {
                    save_btc(out, single_std);
                }
            }
        }
    }
    out.close();
    if (!out) {
        RCLCPP_ERROR_STREAM(btc_logger(), "Failed to write descriptor database:" << file);
        return false;
    }
    return true;
}

bool BtcDescManager::LoadBtcDatabase(const std::string &file, bool require_queryable) {
    std::ifstream in(file, std::ios::binary);
    if (!in.is_open()) {
        RCLCPP_ERROR_STREAM(btc_logger(), "Can not open descriptor database:" << file);
        return false;
    }
    char magic[8] = {0};
    in.read(magic, sizeof(magic));
    const bool with_plane = std::memcmp(magic, kBtcDbMagicV2, sizeof(magic)) == 0;
    if (!in || (!with_plane && std::memcmp(magic, kBtcDbMagicV1, sizeof(magic)) != 0)) {
        RCLCPP_ERROR_STREAM(btc_logger(), "Descriptor database has a wrong format:" << file);
        return false;
    }
    unsigned int frame_num = 0;
    in.read(reinterpret_cast<char *>(&frame_num), sizeof(frame_num));
    if (!in) {
        RCLCPP_ERROR_STREAM(btc_logger(), "Descriptor database is truncated:" << file);
        return false;
    }

    if (require_queryable && (!with_plane || frame_num == 0 || frame_num > kMaxBtcDatabaseFrames)) {
        RCLCPP_ERROR_STREAM(btc_logger(),
                            "Online queries require a V2 database with 1–"
                                << kMaxBtcDatabaseFrames << " frames: " << file << " (frames: " << frame_num << ")");
        return false;
    }

    data_base_.clear();
    plane_cloud_vec_.clear();
    for (unsigned int i = 0; i < frame_num; ++i) {
        unsigned short frame_id = 0;
        unsigned int   btc_num  = 0;
        in.read(reinterpret_cast<char *>(&frame_id), sizeof(frame_id));
        if (!in) {
            RCLCPP_ERROR_STREAM(btc_logger(), "Descriptor database stops at frame " << i << ":" << file);
            return false;
        }
        if (with_plane) {
            // the frame id doubles as the index into plane_cloud_vec_
            if (frame_id != i) {
                RCLCPP_ERROR_STREAM(btc_logger(),
                                    "Frame id " << frame_id << " does not match its order " << i << ":" << file);
                return false;
            }
            pcl::PointCloud<pcl::PointXYZINormal>::Ptr plane_cloud(new pcl::PointCloud<pcl::PointXYZINormal>);
            if (!load_plane_cloud(in, *plane_cloud)) {
                RCLCPP_ERROR_STREAM(btc_logger(), "Failed to load plane cloud of frame " << frame_id << ":" << file);
                return false;
            }
            plane_cloud_vec_.push_back(plane_cloud);
        }
        in.read(reinterpret_cast<char *>(&btc_num), sizeof(btc_num));
        if (!in) {
            RCLCPP_ERROR_STREAM(btc_logger(), "Descriptor database stops at frame " << i << ":" << file);
            return false;
        }
        if (btc_num > kMaxBtcPerFrame) {
            RCLCPP_ERROR_STREAM(btc_logger(), "Descriptor number of frame " << frame_id << " is invalid:" << file);
            return false;
        }
        std::vector<BTC> btcs_vec(btc_num);
        for (unsigned int j = 0; j < btc_num; ++j) {
            if (!load_btc(in, frame_id, btcs_vec[j])) {
                RCLCPP_ERROR_STREAM(btc_logger(),
                                    "Failed to load descriptor " << j << " of frame " << frame_id << ":" << file);
                return false;
            }
        }
        // reuse the insertion of the online stage to keep the hash layout identical
        AddBtcDescs(btcs_vec);
    }
    if (require_queryable) {
        const bool usable = std::any_of(data_base_.begin(), data_base_.end(), [&](const auto &bucket) {
            return std::any_of(bucket.second.begin(), bucket.second.end(), [&](const auto &descriptor) {
                return descriptor.frame_number_ < plane_cloud_vec_.size() &&
                       !plane_cloud_vec_[descriptor.frame_number_]->empty();
            });
        });
        if (!usable || in.peek() != std::char_traits<char>::eof()) {
            RCLCPP_ERROR_STREAM(btc_logger(), "No queryable frames or unexpected trailing data: " << file);
            return false;
        }
    }
    return true;
}

void BtcDescManager::PlaneGeomrtricIcp(const pcl::PointCloud<pcl::PointXYZINormal>::Ptr &source_cloud,
                                       const pcl::PointCloud<pcl::PointXYZINormal>::Ptr &target_cloud,
                                       std::pair<Eigen::Vector3d, Eigen::Matrix3d>      &transform) {
    pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr kd_tree(new pcl::KdTreeFLANN<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr  input_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    for (size_t i = 0; i < target_cloud->size(); i++) {
        pcl::PointXYZ pi;
        pi.x = target_cloud->points[i].x;
        pi.y = target_cloud->points[i].y;
        pi.z = target_cloud->points[i].z;
        input_cloud->push_back(pi);
    }
    kd_tree->setInputCloud(input_cloud);
#if BTC_CERES_HAS_MANIFOLD
    ceres::Manifold *quaternion_manifold = new ceres::EigenQuaternionManifold;
#else
    ceres::LocalParameterization *quaternion_manifold = new ceres::EigenQuaternionParameterization;
#endif
    ceres::Problem       problem;
    ceres::LossFunction *loss_function = nullptr;
    Eigen::Matrix3d      rot           = transform.second;
    Eigen::Quaterniond   q(rot);
    Eigen::Vector3d      t         = transform.first;
    double               para_q[4] = {q.x(), q.y(), q.z(), q.w()};
    double               para_t[3] = {t(0), t(1), t(2)};
    problem.AddParameterBlock(para_q, 4, quaternion_manifold);
    problem.AddParameterBlock(para_t, 3);
    Eigen::Map<Eigen::Quaterniond> q_last_curr(para_q);
    Eigen::Map<Eigen::Vector3d>    t_last_curr(para_t);
    std::vector<int>               pointIdxNKNSearch(1);
    std::vector<float>             pointNKNSquaredDistance(1);
    int                            useful_match = 0;
    for (size_t i = 0; i < source_cloud->size(); i++) {
        pcl::PointXYZINormal searchPoint = source_cloud->points[i];
        Eigen::Vector3d      pi(searchPoint.x, searchPoint.y, searchPoint.z);
        pi = rot * pi + t;
        pcl::PointXYZ use_search_point;
        use_search_point.x = pi[0];
        use_search_point.y = pi[1];
        use_search_point.z = pi[2];
        Eigen::Vector3d ni(searchPoint.normal_x, searchPoint.normal_y, searchPoint.normal_z);
        ni = rot * ni;
        if (kd_tree->nearestKSearch(use_search_point, 1, pointIdxNKNSearch, pointNKNSquaredDistance) > 0) {
            pcl::PointXYZINormal nearstPoint = target_cloud->points[pointIdxNKNSearch[0]];
            Eigen::Vector3d      tpi(nearstPoint.x, nearstPoint.y, nearstPoint.z);
            Eigen::Vector3d      tni(nearstPoint.normal_x, nearstPoint.normal_y, nearstPoint.normal_z);
            Eigen::Vector3d      normal_inc         = ni - tni;
            Eigen::Vector3d      normal_add         = ni + tni;
            double               point_to_point_dis = (pi - tpi).norm();
            double               point_to_plane     = fabs(tni.transpose() * (pi - tpi));
            if ((normal_inc.norm() < config_setting_.normal_threshold_ ||
                 normal_add.norm() < config_setting_.normal_threshold_) &&
                point_to_plane < config_setting_.dis_threshold_ && point_to_point_dis < 3) {
                useful_match++;
                ceres::CostFunction *cost_function;
                Eigen::Vector3d      curr_point(
                    source_cloud->points[i].x, source_cloud->points[i].y, source_cloud->points[i].z);
                Eigen::Vector3d curr_normal(source_cloud->points[i].normal_x,
                                            source_cloud->points[i].normal_y,
                                            source_cloud->points[i].normal_z);

                cost_function = PlaneSolver::Create(curr_point, curr_normal, tpi, tni);
                problem.AddResidualBlock(cost_function, loss_function, para_q, para_t);
            }
        }
    }
    ceres::Solver::Options options;
    options.linear_solver_type           = ceres::SPARSE_NORMAL_CHOLESKY;
    options.max_num_iterations           = 100;
    options.minimizer_progress_to_stdout = false;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    Eigen::Quaterniond q_opt(para_q[3], para_q[0], para_q[1], para_q[2]);
    rot = q_opt.toRotationMatrix();
    t << t_last_curr(0), t_last_curr(1), t_last_curr(2);
    transform.first  = t;
    transform.second = rot;
}

void BtcDescManager::init_voxel_map(const Cloud::ConstPtr &input_cloud, VoxelMap &voxel_map) const {
    for (const auto &point : *input_cloud) {
        const Eigen::Vector3d position = point.getVector3fMap().cast<double>();
        Eigen::Vector3d       voxel    = position / config_setting_.voxel_size_;
        if (!voxel.allFinite() || voxel.cwiseAbs().maxCoeff() > 1e12) {
            continue;  // Leave headroom for BTC's integer voxel hash.
        }
        for (Eigen::Index j = 0; j < voxel.size(); ++j) {
            if (voxel[j] < 0) {
                voxel[j] -= 1.0;
            }
        }
        const VOXEL_LOC location(
            static_cast<int64_t>(voxel[0]), static_cast<int64_t>(voxel[1]), static_cast<int64_t>(voxel[2]));
        auto &cell = voxel_map[location];
        if (!cell) {
            cell = std::make_unique<OctoTree>(config_setting_);
        }
        cell->voxel_points_.push_back(position);
    }
    std::vector<OctoTree *> cells;
    cells.reserve(voxel_map.size());
    for (const auto &entry : voxel_map) {
        cells.push_back(entry.second.get());
    }
    std::for_each(std::execution::par, cells.begin(), cells.end(), [](auto *cell) { cell->init_octo_tree(); });
}

void BtcDescManager::get_plane(const VoxelMap &voxel_map, PlaneCloud::Ptr &plane_cloud) const {
    for (auto iter = voxel_map.begin(); iter != voxel_map.end(); iter++) {
        if (iter->second->plane_ptr_->is_plane_) {
            pcl::PointXYZINormal pi;
            pi.x        = iter->second->plane_ptr_->center_[0];
            pi.y        = iter->second->plane_ptr_->center_[1];
            pi.z        = iter->second->plane_ptr_->center_[2];
            pi.normal_x = iter->second->plane_ptr_->normal_[0];
            pi.normal_y = iter->second->plane_ptr_->normal_[1];
            pi.normal_z = iter->second->plane_ptr_->normal_[2];
            plane_cloud->push_back(pi);
        }
    }
}

void BtcDescManager::get_project_plane(const VoxelMap                      &voxel_map,
                                       std::vector<std::shared_ptr<Plane>> &project_plane_list) const {
    std::vector<std::shared_ptr<Plane>> origin_list;
    for (auto iter = voxel_map.begin(); iter != voxel_map.end(); iter++) {
        if (iter->second->plane_ptr_->is_plane_) {
            origin_list.push_back(iter->second->plane_ptr_);
        }
    }
    if (origin_list.size() < 2) {
        return;
    }
    for (size_t i = 0; i < origin_list.size(); i++)
        origin_list[i]->id_ = 0;
    int current_id = 1;
    for (auto iter = origin_list.end() - 1; iter != origin_list.begin(); iter--) {
        for (auto iter2 = origin_list.begin(); iter2 != iter; iter2++) {
            Eigen::Vector3d normal_diff = (*iter)->normal_ - (*iter2)->normal_;
            Eigen::Vector3d normal_add  = (*iter)->normal_ + (*iter2)->normal_;
            double dis1 = fabs((*iter)->normal_(0) * (*iter2)->center_(0) + (*iter)->normal_(1) * (*iter2)->center_(1) +
                               (*iter)->normal_(2) * (*iter2)->center_(2) + (*iter)->d_);
            double dis2 = fabs((*iter2)->normal_(0) * (*iter)->center_(0) + (*iter2)->normal_(1) * (*iter)->center_(1) +
                               (*iter2)->normal_(2) * (*iter)->center_(2) + (*iter2)->d_);
            if (normal_diff.norm() < config_setting_.plane_merge_normal_thre_ ||
                normal_add.norm() < config_setting_.plane_merge_normal_thre_)
                if (dis1 < config_setting_.plane_merge_dis_thre_ && dis2 < config_setting_.plane_merge_dis_thre_) {
                    if ((*iter)->id_ == 0 && (*iter2)->id_ == 0) {
                        (*iter)->id_  = current_id;
                        (*iter2)->id_ = current_id;
                        current_id++;
                    } else if ((*iter)->id_ == 0 && (*iter2)->id_ != 0)
                        (*iter)->id_ = (*iter2)->id_;
                    else if ((*iter)->id_ != 0 && (*iter2)->id_ == 0)
                        (*iter2)->id_ = (*iter)->id_;
                }
        }
    }
    std::vector<std::shared_ptr<Plane>> merge_list;
    std::vector<int>                    merge_flag;

    for (size_t i = 0; i < origin_list.size(); i++) {
        auto it = std::find(merge_flag.begin(), merge_flag.end(), origin_list[i]->id_);
        if (it != merge_flag.end())
            continue;
        if (origin_list[i]->id_ == 0) {
            continue;
        }
        std::shared_ptr<Plane> merge_plane(new Plane);
        (*merge_plane) = (*origin_list[i]);
        bool is_merge  = false;
        for (size_t j = 0; j < origin_list.size(); j++) {
            if (i == j)
                continue;
            if (origin_list[j]->id_ == origin_list[i]->id_) {
                is_merge = true;
                Eigen::Matrix3d P_PT1 =
                    (merge_plane->covariance_ + merge_plane->center_ * merge_plane->center_.transpose()) *
                    merge_plane->points_size_;
                Eigen::Matrix3d P_PT2 =
                    (origin_list[j]->covariance_ + origin_list[j]->center_ * origin_list[j]->center_.transpose()) *
                    origin_list[j]->points_size_;
                Eigen::Vector3d merge_center = (merge_plane->center_ * merge_plane->points_size_ +
                                                origin_list[j]->center_ * origin_list[j]->points_size_) /
                                               (merge_plane->points_size_ + origin_list[j]->points_size_);
                Eigen::Matrix3d merge_covariance =
                    (P_PT1 + P_PT2) / (merge_plane->points_size_ + origin_list[j]->points_size_) -
                    merge_center * merge_center.transpose();
                merge_plane->covariance_  = merge_covariance;
                merge_plane->center_      = merge_center;
                merge_plane->points_size_ = merge_plane->points_size_ + origin_list[j]->points_size_;
                merge_plane->sub_plane_num_++;
                // for (size_t k = 0; k < origin_list[j]->cloud.size(); k++) {
                //   merge_plane->cloud.points.push_back(origin_list[j]->cloud.points[k]);
                // }
                Eigen::EigenSolver<Eigen::Matrix3d> es(merge_plane->covariance_);
                Eigen::Matrix3cd                    evecs = es.eigenvectors();
                Eigen::Vector3cd                    evals = es.eigenvalues();
                Eigen::Vector3d                     evalsReal;
                evalsReal = evals.real();
                Eigen::Matrix3f::Index evalsMin, evalsMax;
                evalsReal.rowwise().sum().minCoeff(&evalsMin);
                evalsReal.rowwise().sum().maxCoeff(&evalsMax);
                Eigen::Vector3d evecMin = evecs.real().col(evalsMin);
                merge_plane->normal_ << evecs.real()(0, evalsMin), evecs.real()(1, evalsMin), evecs.real()(2, evalsMin);
                merge_plane->radius_            = sqrt(evalsReal(evalsMax));
                merge_plane->d_                 = -(merge_plane->normal_(0) * merge_plane->center_(0) +
                                    merge_plane->normal_(1) * merge_plane->center_(1) +
                                    merge_plane->normal_(2) * merge_plane->center_(2));
                merge_plane->p_center_.x        = merge_plane->center_(0);
                merge_plane->p_center_.y        = merge_plane->center_(1);
                merge_plane->p_center_.z        = merge_plane->center_(2);
                merge_plane->p_center_.normal_x = merge_plane->normal_(0);
                merge_plane->p_center_.normal_y = merge_plane->normal_(1);
                merge_plane->p_center_.normal_z = merge_plane->normal_(2);
            }
        }
        if (is_merge) {
            merge_flag.push_back(merge_plane->id_);
            merge_list.push_back(merge_plane);
        }
    }
    project_plane_list = merge_list;
}

void BtcDescManager::merge_plane(std::vector<std::shared_ptr<Plane>> &origin_list,
                                 std::vector<std::shared_ptr<Plane>> &merge_plane_list) const {
    if (origin_list.size() == 1) {
        merge_plane_list = origin_list;
        return;
    }
    for (size_t i = 0; i < origin_list.size(); i++)
        origin_list[i]->id_ = 0;
    int current_id = 1;
    for (auto iter = origin_list.end() - 1; iter != origin_list.begin(); iter--) {
        for (auto iter2 = origin_list.begin(); iter2 != iter; iter2++) {
            Eigen::Vector3d normal_diff = (*iter)->normal_ - (*iter2)->normal_;
            Eigen::Vector3d normal_add  = (*iter)->normal_ + (*iter2)->normal_;
            double dis1 = fabs((*iter)->normal_(0) * (*iter2)->center_(0) + (*iter)->normal_(1) * (*iter2)->center_(1) +
                               (*iter)->normal_(2) * (*iter2)->center_(2) + (*iter)->d_);
            double dis2 = fabs((*iter2)->normal_(0) * (*iter)->center_(0) + (*iter2)->normal_(1) * (*iter)->center_(1) +
                               (*iter2)->normal_(2) * (*iter)->center_(2) + (*iter2)->d_);
            if (normal_diff.norm() < config_setting_.plane_merge_normal_thre_ ||
                normal_add.norm() < config_setting_.plane_merge_normal_thre_)
                if (dis1 < config_setting_.plane_merge_dis_thre_ && dis2 < config_setting_.plane_merge_dis_thre_) {
                    if ((*iter)->id_ == 0 && (*iter2)->id_ == 0) {
                        (*iter)->id_  = current_id;
                        (*iter2)->id_ = current_id;
                        current_id++;
                    } else if ((*iter)->id_ == 0 && (*iter2)->id_ != 0)
                        (*iter)->id_ = (*iter2)->id_;
                    else if ((*iter)->id_ != 0 && (*iter2)->id_ == 0)
                        (*iter2)->id_ = (*iter)->id_;
                }
        }
    }
    std::vector<int> merge_flag;

    for (size_t i = 0; i < origin_list.size(); i++) {
        auto it = std::find(merge_flag.begin(), merge_flag.end(), origin_list[i]->id_);
        if (it != merge_flag.end())
            continue;
        if (origin_list[i]->id_ == 0) {
            merge_plane_list.push_back(origin_list[i]);
            continue;
        }
        std::shared_ptr<Plane> merge_plane(new Plane);
        (*merge_plane) = (*origin_list[i]);
        bool is_merge  = false;
        for (size_t j = 0; j < origin_list.size(); j++) {
            if (i == j)
                continue;
            if (origin_list[j]->id_ == origin_list[i]->id_) {
                is_merge = true;
                Eigen::Matrix3d P_PT1 =
                    (merge_plane->covariance_ + merge_plane->center_ * merge_plane->center_.transpose()) *
                    merge_plane->points_size_;
                Eigen::Matrix3d P_PT2 =
                    (origin_list[j]->covariance_ + origin_list[j]->center_ * origin_list[j]->center_.transpose()) *
                    origin_list[j]->points_size_;
                Eigen::Vector3d merge_center = (merge_plane->center_ * merge_plane->points_size_ +
                                                origin_list[j]->center_ * origin_list[j]->points_size_) /
                                               (merge_plane->points_size_ + origin_list[j]->points_size_);
                Eigen::Matrix3d merge_covariance =
                    (P_PT1 + P_PT2) / (merge_plane->points_size_ + origin_list[j]->points_size_) -
                    merge_center * merge_center.transpose();
                merge_plane->covariance_  = merge_covariance;
                merge_plane->center_      = merge_center;
                merge_plane->points_size_ = merge_plane->points_size_ + origin_list[j]->points_size_;
                merge_plane->sub_plane_num_ += origin_list[j]->sub_plane_num_;
                // for (size_t k = 0; k < origin_list[j]->cloud.size(); k++) {
                //   merge_plane->cloud.points.push_back(origin_list[j]->cloud.points[k]);
                // }
                Eigen::EigenSolver<Eigen::Matrix3d> es(merge_plane->covariance_);
                Eigen::Matrix3cd                    evecs = es.eigenvectors();
                Eigen::Vector3cd                    evals = es.eigenvalues();
                Eigen::Vector3d                     evalsReal;
                evalsReal = evals.real();
                Eigen::Matrix3f::Index evalsMin, evalsMax;
                evalsReal.rowwise().sum().minCoeff(&evalsMin);
                evalsReal.rowwise().sum().maxCoeff(&evalsMax);
                Eigen::Vector3d evecMin = evecs.real().col(evalsMin);
                merge_plane->normal_ << evecs.real()(0, evalsMin), evecs.real()(1, evalsMin), evecs.real()(2, evalsMin);
                merge_plane->radius_            = sqrt(evalsReal(evalsMax));
                merge_plane->d_                 = -(merge_plane->normal_(0) * merge_plane->center_(0) +
                                    merge_plane->normal_(1) * merge_plane->center_(1) +
                                    merge_plane->normal_(2) * merge_plane->center_(2));
                merge_plane->p_center_.x        = merge_plane->center_(0);
                merge_plane->p_center_.y        = merge_plane->center_(1);
                merge_plane->p_center_.z        = merge_plane->center_(2);
                merge_plane->p_center_.normal_x = merge_plane->normal_(0);
                merge_plane->p_center_.normal_y = merge_plane->normal_(1);
                merge_plane->p_center_.normal_z = merge_plane->normal_(2);
            }
        }
        if (is_merge) {
            merge_flag.push_back(merge_plane->id_);
            merge_plane_list.push_back(merge_plane);
        }
    }
}

void BtcDescManager::binary_extractor(const std::vector<std::shared_ptr<Plane>> &proj_plane_list,
                                      const Cloud::ConstPtr                     &input_cloud,
                                      std::vector<BinaryDescriptor>             &binary_descriptor_list,
                                      bool                                       online) const {
    binary_descriptor_list.clear();
    std::vector<BinaryDescriptor> temp_binary_list;
    Eigen::Vector3d               last_normal(0, 0, 0);
    int                           useful_proj_num = 0;
    for (int i = 0; i < proj_plane_list.size(); i++) {
        std::vector<BinaryDescriptor> prepare_binary_list;
        Eigen::Vector3d               proj_center = proj_plane_list[i]->center_;
        Eigen::Vector3d               proj_normal = proj_plane_list[i]->normal_;
        if (proj_normal.z() < 0) {
            proj_normal = -proj_normal;
        }
        // 这个地方理论上来说应该是
        // (proj_normal - last_normal).norm() > 0.3，如果系统效果一般可以试试改这里
        if ((proj_normal - last_normal).norm() < 0.3 || (proj_normal + last_normal).norm() > 0.3) {
            last_normal = proj_normal;
            if (!online || print_debug_info_) {
                std::cout << "[Description] reference plane normal:" << proj_normal.transpose()
                          << ", center:" << proj_center.transpose() << std::endl;
            }
            useful_proj_num++;
            extract_binary(proj_center, proj_normal, input_cloud, prepare_binary_list);
            for (auto bi : prepare_binary_list) {
                temp_binary_list.push_back(bi);
            }
            if (useful_proj_num == config_setting_.proj_plane_num_) {
                break;
            }
        }
    }
    non_maxi_suppression(temp_binary_list);
    if (config_setting_.useful_corner_num_ > temp_binary_list.size()) {
        binary_descriptor_list = temp_binary_list;
    } else {
        std::sort(temp_binary_list.begin(), temp_binary_list.end(), binary_greater_sort);
        for (size_t i = 0; i < config_setting_.useful_corner_num_; i++) {
            binary_descriptor_list.push_back(temp_binary_list[i]);
        }
    }
    return;
}

void BtcDescManager::extract_binary(const Eigen::Vector3d         &project_center,
                                    const Eigen::Vector3d         &project_normal,
                                    const Cloud::ConstPtr         &input_cloud,
                                    std::vector<BinaryDescriptor> &binary_list) const {
    binary_list.clear();
    double                       binary_min_dis     = config_setting_.summary_min_thre_;
    double                       resolution         = config_setting_.proj_image_resolution_;
    double                       dis_threshold_min  = config_setting_.proj_dis_min_;
    double                       dis_threshold_max  = config_setting_.proj_dis_max_;
    double                       high_inc           = config_setting_.proj_image_high_inc_;
    bool                         line_filter_enable = config_setting_.line_filter_enable_;
    double                       A                  = project_normal[0];
    double                       B                  = project_normal[1];
    double                       C                  = project_normal[2];
    double                       D = -(A * project_center[0] + B * project_center[1] + C * project_center[2]);
    std::vector<Eigen::Vector3d> projection_points;
    // Eigen::Vector3d x_axis(1, 1, 0);
    Eigen::Vector3d x_axis(1, 0, 0);
    if (C != 0) {
        x_axis[2] = -(A + B) / C;
    } else if (B != 0) {
        x_axis[1] = -A / B;
    } else {
        x_axis[0] = 0;
        x_axis[1] = 1;
    }
    x_axis.normalize();
    Eigen::Vector3d y_axis = project_normal.cross(x_axis);
    y_axis.normalize();
    double                         ax = x_axis[0];
    double                         bx = x_axis[1];
    double                         cx = x_axis[2];
    double                         dx = -(ax * project_center[0] + bx * project_center[1] + cx * project_center[2]);
    double                         ay = y_axis[0];
    double                         by = y_axis[1];
    double                         cy = y_axis[2];
    double                         dy = -(ay * project_center[0] + by * project_center[1] + cy * project_center[2]);
    std::vector<Eigen::Vector2d>   point_list_2d;
    pcl::PointCloud<pcl::PointXYZ> point_list_3d;
    std::vector<double>            dis_list_2d;
    for (size_t i = 0; i < input_cloud->size(); i++) {
        double        x   = input_cloud->points[i].x;
        double        y   = input_cloud->points[i].y;
        double        z   = input_cloud->points[i].z;
        double        dis = x * A + y * B + z * C + D;
        pcl::PointXYZ pi;
        if (dis < dis_threshold_min || dis > dis_threshold_max) {
            continue;
        } else {
            if (dis > dis_threshold_min && dis <= dis_threshold_max) {
                pi.x = x;
                pi.y = y;
                pi.z = z;
            }
        }
        Eigen::Vector3d cur_project;

        cur_project[0] = (-A * (B * y + C * z + D) + x * (B * B + C * C)) / (A * A + B * B + C * C);
        cur_project[1] = (-B * (A * x + C * z + D) + y * (A * A + C * C)) / (A * A + B * B + C * C);
        cur_project[2] = (-C * (A * x + B * y + D) + z * (A * A + B * B)) / (A * A + B * B + C * C);
        pcl::PointXYZ p;
        p.x              = cur_project[0];
        p.y              = cur_project[1];
        p.z              = cur_project[2];
        double project_x = cur_project[0] * ay + cur_project[1] * by + cur_project[2] * cy + dy;
        double project_y = cur_project[0] * ax + cur_project[1] * bx + cur_project[2] * cx + dx;
        if (!std::isfinite(project_x) || !std::isfinite(project_y) || !std::isfinite(dis)) {
            continue;
        }
        point_list_2d.emplace_back(project_x, project_y);
        dis_list_2d.push_back(dis);
        point_list_3d.points.push_back(pi);
    }
    double min_x = 10;
    double max_x = -10;
    double min_y = 10;
    double max_y = -10;
    if (point_list_2d.size() <= 5) {
        return;
    }
    for (auto pi : point_list_2d) {
        if (pi[0] < min_x) {
            min_x = pi[0];
        }
        if (pi[0] > max_x) {
            max_x = pi[0];
        }
        if (pi[1] < min_y) {
            min_y = pi[1];
        }
        if (pi[1] > max_y) {
            max_y = pi[1];
        }
    }
    // segment project cloud
    int              segmen_base_num      = 5;
    double           segmen_len           = segmen_base_num * resolution;
    const double     cols                 = (max_x - min_x) / resolution + segmen_base_num;
    const double     rows                 = (max_y - min_y) / resolution + segmen_base_num;
    constexpr double max_projection_cells = 2000000;
    const double     bin_count            = (dis_threshold_max - dis_threshold_min) / high_inc;
    if (!std::isfinite(cols) || !std::isfinite(rows) || cols * rows > max_projection_cells || cols < segmen_base_num ||
        rows < segmen_base_num || bin_count < 1 || bin_count >= 256) {
        return;
    }
    const int cut_num       = static_cast<int>(bin_count);
    int       x_segment_num = (max_x - min_x) / segmen_len + 1;
    int       y_segment_num = (max_y - min_y) / segmen_len + 1;
    const int x_axis_len    = static_cast<int>(cols);
    const int y_axis_len    = static_cast<int>(rows);

    std::vector<double> **dis_container    = new std::vector<double> *[x_axis_len];
    BinaryDescriptor    **binary_container = new BinaryDescriptor *[x_axis_len];
    for (int i = 0; i < x_axis_len; i++) {
        dis_container[i]    = new std::vector<double>[y_axis_len];
        binary_container[i] = new BinaryDescriptor[y_axis_len];
    }
    double **img_count = new double *[x_axis_len];
    for (int i = 0; i < x_axis_len; i++) {
        img_count[i] = new double[y_axis_len];
    }
    double **dis_array = new double *[x_axis_len];
    for (int i = 0; i < x_axis_len; i++) {
        dis_array[i] = new double[y_axis_len];
    }
    double **mean_x_list = new double *[x_axis_len];
    for (int i = 0; i < x_axis_len; i++) {
        mean_x_list[i] = new double[y_axis_len];
    }
    double **mean_y_list = new double *[x_axis_len];
    for (int i = 0; i < x_axis_len; i++) {
        mean_y_list[i] = new double[y_axis_len];
    }
    for (int x = 0; x < x_axis_len; x++) {
        for (int y = 0; y < y_axis_len; y++) {
            img_count[x][y]   = 0;
            mean_x_list[x][y] = 0;
            mean_y_list[x][y] = 0;
            dis_array[x][y]   = 0;
            std::vector<double> single_dis_container;
            dis_container[x][y] = single_dis_container;
        }
    }

    for (size_t i = 0; i < point_list_2d.size(); i++) {
        int x_index = (int)((point_list_2d[i][0] - min_x) / resolution);
        int y_index = (int)((point_list_2d[i][1] - min_y) / resolution);
        mean_x_list[x_index][y_index] += point_list_2d[i][0];
        mean_y_list[x_index][y_index] += point_list_2d[i][1];
        img_count[x_index][y_index]++;
        dis_container[x_index][y_index].push_back(dis_list_2d[i]);
    }

    for (int x = 0; x < x_axis_len; x++) {
        for (int y = 0; y < y_axis_len; y++) {
            // calc segment dis array
            if (img_count[x][y] > 0) {
                std::vector<bool>   occup_list;
                std::vector<double> cnt_list;
                BinaryDescriptor    single_binary;
                for (size_t i = 0; i < cut_num; i++) {
                    cnt_list.push_back(0);
                    occup_list.push_back(false);
                }
                for (size_t j = 0; j < dis_container[x][y].size(); j++) {
                    int cnt_index = (dis_container[x][y][j] - dis_threshold_min) / high_inc;
                    if (cnt_index >= 0 && cnt_index < cut_num) {
                        cnt_list[cnt_index]++;
                    }
                }
                double segmnt_dis = 0;
                for (size_t i = 0; i < cut_num; i++) {
                    if (cnt_list[i] >= 1) {
                        segmnt_dis++;
                        occup_list[i] = true;
                    }
                }
                dis_array[x][y]             = segmnt_dis;
                single_binary.occupy_array_ = occup_list;
                single_binary.summary_      = segmnt_dis;
                binary_container[x][y]      = single_binary;
            }
        }
    }

    // filter by distance
    std::vector<double> max_dis_list;
    std::vector<int>    max_dis_x_index_list;
    std::vector<int>    max_dis_y_index_list;

    for (int x_segment_index = 0; x_segment_index < x_segment_num; x_segment_index++) {
        for (int y_segment_index = 0; y_segment_index < y_segment_num; y_segment_index++) {
            double max_dis         = 0;
            int    max_dis_x_index = -10;
            int    max_dis_y_index = -10;
            for (int x_index = x_segment_index * segmen_base_num; x_index < (x_segment_index + 1) * segmen_base_num;
                 x_index++) {
                for (int y_index = y_segment_index * segmen_base_num; y_index < (y_segment_index + 1) * segmen_base_num;
                     y_index++) {
                    if (dis_array[x_index][y_index] > max_dis) {
                        max_dis         = dis_array[x_index][y_index];
                        max_dis_x_index = x_index;
                        max_dis_y_index = y_index;
                    }
                }
            }
            if (max_dis >= binary_min_dis) {
                max_dis_list.push_back(max_dis);
                max_dis_x_index_list.push_back(max_dis_x_index);
                max_dis_y_index_list.push_back(max_dis_y_index);
            }
        }
    }
    // calc line or not
    std::vector<Eigen::Vector2i> direction_list;
    Eigen::Vector2i              d(0, 1);
    direction_list.push_back(d);
    d << 1, 0;
    direction_list.push_back(d);
    d << 1, 1;
    direction_list.push_back(d);
    d << 1, -1;
    direction_list.push_back(d);
    for (size_t i = 0; i < max_dis_list.size(); i++) {
        Eigen::Vector2i p(max_dis_x_index_list[i], max_dis_y_index_list[i]);
        if (p[0] <= 0 || p[0] >= x_axis_len - 1 || p[1] <= 0 || p[1] >= y_axis_len - 1) {
            continue;
        }
        bool is_add = true;

        if (line_filter_enable) {
            for (int j = 0; j < 4; j++) {
                Eigen::Vector2i p(max_dis_x_index_list[i], max_dis_y_index_list[i]);
                if (p[0] <= 0 || p[0] >= x_axis_len - 1 || p[1] <= 0 || p[1] >= y_axis_len - 1) {
                    continue;
                }
                Eigen::Vector2i p1        = p + direction_list[j];
                Eigen::Vector2i p2        = p - direction_list[j];
                double          threshold = dis_array[p[0]][p[1]] - 3;
                if (dis_array[p1[0]][p1[1]] >= threshold) {
                    if (dis_array[p2[0]][p2[1]] >= 0.5 * dis_array[p[0]][p[1]]) {
                        is_add = false;
                    }
                }
                if (dis_array[p2[0]][p2[1]] >= threshold) {
                    if (dis_array[p1[0]][p1[1]] >= 0.5 * dis_array[p[0]][p[1]]) {
                        is_add = false;
                    }
                }
                if (dis_array[p1[0]][p1[1]] >= threshold) {
                    if (dis_array[p2[0]][p2[1]] >= threshold) {
                        is_add = false;
                    }
                }
                if (dis_array[p2[0]][p2[1]] >= threshold) {
                    if (dis_array[p1[0]][p1[1]] >= threshold) {
                        is_add = false;
                    }
                }
            }
        }
        if (is_add) {
            double px = mean_x_list[max_dis_x_index_list[i]][max_dis_y_index_list[i]] /
                        img_count[max_dis_x_index_list[i]][max_dis_y_index_list[i]];
            double py = mean_y_list[max_dis_x_index_list[i]][max_dis_y_index_list[i]] /
                        img_count[max_dis_x_index_list[i]][max_dis_y_index_list[i]];
            Eigen::Vector3d coord = py * x_axis + px * y_axis + project_center;
            pcl::PointXYZ   pi;
            pi.x                           = coord[0];
            pi.y                           = coord[1];
            pi.z                           = coord[2];
            BinaryDescriptor single_binary = binary_container[max_dis_x_index_list[i]][max_dis_y_index_list[i]];
            single_binary.location_        = coord;
            binary_list.push_back(single_binary);
        }
    }
    for (int i = 0; i < x_axis_len; i++) {
        delete[] binary_container[i];
        delete[] dis_container[i];
        delete[] img_count[i];
        delete[] dis_array[i];
        delete[] mean_x_list[i];
        delete[] mean_y_list[i];
    }
    delete[] binary_container;
    delete[] dis_container;
    delete[] img_count;
    delete[] dis_array;
    delete[] mean_x_list;
    delete[] mean_y_list;
}

void BtcDescManager::non_maxi_suppression(std::vector<BinaryDescriptor> &binary_list) const {
    if (binary_list.empty()) {
        return;
    }
    pcl::PointCloud<pcl::PointXYZ>::Ptr prepare_key_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::KdTreeFLANN<pcl::PointXYZ>     kd_tree;
    std::vector<int>                    pre_count_list;
    std::vector<bool>                   is_add_list;
    for (auto var : binary_list) {
        pcl::PointXYZ pi;
        pi.x = var.location_[0];
        pi.y = var.location_[1];
        pi.z = var.location_[2];
        prepare_key_cloud->push_back(pi);
        pre_count_list.push_back(var.summary_);
        is_add_list.push_back(true);
    }
    kd_tree.setInputCloud(prepare_key_cloud);
    std::vector<int>   pointIdxRadiusSearch;
    std::vector<float> pointRadiusSquaredDistance;
    double             radius = config_setting_.non_max_suppression_radius_;
    for (size_t i = 0; i < prepare_key_cloud->size(); i++) {
        pcl::PointXYZ searchPoint = prepare_key_cloud->points[i];
        if (kd_tree.radiusSearch(searchPoint, radius, pointIdxRadiusSearch, pointRadiusSquaredDistance) > 0) {
            Eigen::Vector3d pi(searchPoint.x, searchPoint.y, searchPoint.z);
            for (size_t j = 0; j < pointIdxRadiusSearch.size(); ++j) {
                Eigen::Vector3d pj(prepare_key_cloud->points[pointIdxRadiusSearch[j]].x,
                                   prepare_key_cloud->points[pointIdxRadiusSearch[j]].y,
                                   prepare_key_cloud->points[pointIdxRadiusSearch[j]].z);
                if (pointIdxRadiusSearch[j] == i) {
                    continue;
                }
                if (pre_count_list[i] <= pre_count_list[pointIdxRadiusSearch[j]]) {
                    is_add_list[i] = false;
                }
            }
        }
    }
    std::vector<BinaryDescriptor> pass_binary_list;
    for (size_t i = 0; i < is_add_list.size(); i++) {
        if (is_add_list[i]) {
            pass_binary_list.push_back(binary_list[i]);
        }
    }
    binary_list.clear();
    for (auto var : pass_binary_list) {
        binary_list.push_back(var);
    }
    return;
}

void BtcDescManager::generate_btc(const std::vector<BinaryDescriptor> &binary_list,
                                  const int                           &frame_id,
                                  std::vector<BTC>                    &btc_list) const {
    if (binary_list.size() < 3) {
        return;
    }
    double                              scale = 1.0 / config_setting_.std_side_resolution_;
    std::unordered_map<VOXEL_LOC, bool> feat_map;
    pcl::PointCloud<pcl::PointXYZ>      key_cloud;
    for (auto var : binary_list) {
        pcl::PointXYZ pi;
        pi.x = var.location_[0];
        pi.y = var.location_[1];
        pi.z = var.location_[2];
        key_cloud.push_back(pi);
    }
    pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr kd_tree(new pcl::KdTreeFLANN<pcl::PointXYZ>);
    kd_tree->setInputCloud(key_cloud.makeShared());
    const int K = std::min(static_cast<int>(config_setting_.descriptor_near_num_), static_cast<int>(key_cloud.size()));
    std::vector<int>   pointIdxNKNSearch(K);
    std::vector<float> pointNKNSquaredDistance(K);
    for (size_t i = 0; i < key_cloud.size(); i++) {
        pcl::PointXYZ searchPoint = key_cloud.points[i];
        const int     found       = kd_tree->nearestKSearch(searchPoint, K, pointIdxNKNSearch, pointNKNSquaredDistance);
        if (found >= 3) {
            for (int m = 1; m < found - 1; m++) {
                for (int n = m + 1; n < found; n++) {
                    pcl::PointXYZ p1 = searchPoint;
                    pcl::PointXYZ p2 = key_cloud.points[pointIdxNKNSearch[m]];
                    pcl::PointXYZ p3 = key_cloud.points[pointIdxNKNSearch[n]];
                    double        a  = sqrt(pow(p1.x - p2.x, 2) + pow(p1.y - p2.y, 2) + pow(p1.z - p2.z, 2));
                    double        b  = sqrt(pow(p1.x - p3.x, 2) + pow(p1.y - p3.y, 2) + pow(p1.z - p3.z, 2));
                    double        c  = sqrt(pow(p3.x - p2.x, 2) + pow(p3.y - p2.y, 2) + pow(p3.z - p2.z, 2));
                    if (a > config_setting_.descriptor_max_len_ || b > config_setting_.descriptor_max_len_ ||
                        c > config_setting_.descriptor_max_len_ || a < config_setting_.descriptor_min_len_ ||
                        b < config_setting_.descriptor_min_len_ || c < config_setting_.descriptor_min_len_) {
                        continue;
                    }
                    double          temp;
                    Eigen::Vector3d A, B, C;
                    Eigen::Vector3i l1, l2, l3;
                    Eigen::Vector3i l_temp;
                    l1 << 1, 2, 0;
                    l2 << 1, 0, 3;
                    l3 << 0, 2, 3;
                    if (a > b) {
                        temp   = a;
                        a      = b;
                        b      = temp;
                        l_temp = l1;
                        l1     = l2;
                        l2     = l_temp;
                    }
                    if (b > c) {
                        temp   = b;
                        b      = c;
                        c      = temp;
                        l_temp = l2;
                        l2     = l3;
                        l3     = l_temp;
                    }
                    if (a > b) {
                        temp   = a;
                        a      = b;
                        b      = temp;
                        l_temp = l1;
                        l1     = l2;
                        l2     = l_temp;
                    }
                    if (fabs(c - (a + b)) < 0.2) {
                        continue;
                    }

                    pcl::PointXYZ d_p;
                    d_p.x = a * 1000;
                    d_p.y = b * 1000;
                    d_p.z = c * 1000;
                    VOXEL_LOC        position((int64_t)d_p.x, (int64_t)d_p.y, (int64_t)d_p.z);
                    auto             iter = feat_map.find(position);
                    BinaryDescriptor binary_A;
                    BinaryDescriptor binary_B;
                    BinaryDescriptor binary_C;
                    if (iter == feat_map.end()) {
                        if (l1[0] == l2[0]) {
                            A << p1.x, p1.y, p1.z;
                            binary_A = binary_list[i];
                        } else if (l1[1] == l2[1]) {
                            A << p2.x, p2.y, p2.z;
                            binary_A = binary_list[pointIdxNKNSearch[m]];
                        } else {
                            A << p3.x, p3.y, p3.z;
                            binary_A = binary_list[pointIdxNKNSearch[n]];
                        }
                        if (l1[0] == l3[0]) {
                            B << p1.x, p1.y, p1.z;
                            binary_B = binary_list[i];
                        } else if (l1[1] == l3[1]) {
                            B << p2.x, p2.y, p2.z;
                            binary_B = binary_list[pointIdxNKNSearch[m]];
                        } else {
                            B << p3.x, p3.y, p3.z;
                            binary_B = binary_list[pointIdxNKNSearch[n]];
                        }
                        if (l2[0] == l3[0]) {
                            C << p1.x, p1.y, p1.z;
                            binary_C = binary_list[i];
                        } else if (l2[1] == l3[1]) {
                            C << p2.x, p2.y, p2.z;
                            binary_C = binary_list[pointIdxNKNSearch[m]];
                        } else {
                            C << p3.x, p3.y, p3.z;
                            binary_C = binary_list[pointIdxNKNSearch[n]];
                        }
                        BTC single_descriptor;
                        single_descriptor.binary_A_ = binary_A;
                        single_descriptor.binary_B_ = binary_B;
                        single_descriptor.binary_C_ = binary_C;
                        single_descriptor.center_   = (A + B + C) / 3;
                        single_descriptor.triangle_ << scale * a, scale * b, scale * c;
                        single_descriptor.angle_.setZero();
                        single_descriptor.frame_number_ = frame_id;
                        feat_map[position]              = true;
                        btc_list.push_back(single_descriptor);
                    }
                }
            }
        }
    }
}

void BtcDescManager::candidate_selector(const std::vector<BTC>    &btcs,
                                        int                        skip_near,
                                        std::vector<BTCMatchList> &candidates) const {
    std::vector<std::vector<const BTC *>> matches(btcs.size());
    std::vector<std::size_t>              indices(btcs.size());
    std::iota(indices.begin(), indices.end(), 0);
    std::for_each(std::execution::par, indices.begin(), indices.end(), [&](std::size_t i) {
        const auto  &descriptor = btcs[i];
        const double threshold  = descriptor.triangle_.norm() * config_setting_.rough_dis_threshold_;
        auto        &selected   = matches[i];
        for (int x = -1; x <= 1; ++x) {
            for (int y = -1; y <= 1; ++y) {
                for (int z = -1; z <= 1; ++z) {
                    const BTC_LOC         position(static_cast<int>(descriptor.triangle_.x() + x),
                                           static_cast<int>(descriptor.triangle_.y() + y),
                                           static_cast<int>(descriptor.triangle_.z() + z));
                    const Eigen::Vector3d center(position.x + 0.5, position.y + 0.5, position.z + 0.5);
                    if ((descriptor.triangle_ - center).norm() >= 1.5) {
                        continue;
                    }
                    const auto bucket = data_base_.find(position);
                    if (bucket == data_base_.end()) {
                        continue;
                    }
                    for (const auto &stored : bucket->second) {
                        const auto id = stored.frame_number_;
                        if (id >= kMaxBtcDatabaseFrames || id >= plane_cloud_vec_.size() || !plane_cloud_vec_[id] ||
                            plane_cloud_vec_[id]->empty() || descriptor.frame_number_ - id <= skip_near ||
                            (descriptor.triangle_ - stored.triangle_).norm() >= threshold) {
                            continue;
                        }
                        const double similarity = (binary_similarity(descriptor.binary_A_, stored.binary_A_) +
                                                   binary_similarity(descriptor.binary_B_, stored.binary_B_) +
                                                   binary_similarity(descriptor.binary_C_, stored.binary_C_)) /
                                                  3;
                        if (similarity > config_setting_.similarity_threshold_) {
                            selected.push_back(&stored);
                        }
                    }
                }
            }
        }
    });

    using MatchReferences = std::vector<std::pair<const BTC *, const BTC *>>;
    std::map<int, MatchReferences> by_frame;
    for (std::size_t i = 0; i < btcs.size(); ++i) {
        for (const auto *match : matches[i]) {
            by_frame[match->frame_number_].emplace_back(&btcs[i], match);
        }
    }
    std::vector<decltype(by_frame)::const_iterator> ranked;
    for (auto frame = by_frame.cbegin(); frame != by_frame.cend(); ++frame) {
        if (frame->second.size() >= 5) {
            ranked.push_back(frame);
        }
    }
    // The former vote scan broke ties by ascending frame ID.
    std::stable_sort(
        ranked.begin(), ranked.end(), [](const auto &a, const auto &b) { return a->second.size() > b->second.size(); });
    for (std::size_t i = 0; i < ranked.size() && static_cast<int>(i) < config_setting_.candidate_num_; ++i) {
        const auto  &frame = *ranked[i];
        BTCMatchList candidate{};
        candidate.match_id_    = {btcs.front().frame_number_, frame.first};
        candidate.match_frame_ = frame.first;
        candidate.match_list_.reserve(frame.second.size());
        for (const auto &pair : frame.second) {
            candidate.match_list_.emplace_back(*pair.first, *pair.second);
        }
        candidates.push_back(std::move(candidate));
    }
}

void BtcDescManager::candidate_verify(const BTCMatchList                          &candidate_matcher,
                                      const PlaneCloud::ConstPtr                  &query_planes,
                                      double                                      &verify_score,
                                      std::pair<Eigen::Vector3d, Eigen::Matrix3d> &relative_pose,
                                      std::vector<std::pair<BTC, BTC>>            &sucess_match_list) const {
    sucess_match_list.clear();
    double              dis_threshold = 3;
    int                 skip_len      = (int)(candidate_matcher.match_list_.size() / 50) + 1;
    int                 use_size      = candidate_matcher.match_list_.size() / skip_len;
    std::vector<size_t> index(use_size);
    std::vector<int>    vote_list(use_size);
    for (size_t i = 0; i < index.size(); i++) {
        index[i] = i;
    }
    std::for_each(std::execution::par, index.begin(), index.end(), [&](const size_t &i) {
        const auto     &single_pair = candidate_matcher.match_list_[i * skip_len];
        int             vote        = 0;
        Eigen::Matrix3d test_rot;
        Eigen::Vector3d test_t;
        triangle_solver(single_pair, test_t, test_rot);
        for (size_t j = 0; j < candidate_matcher.match_list_.size(); j++) {
            const auto     &verify_pair = candidate_matcher.match_list_[j];
            Eigen::Vector3d A           = verify_pair.first.binary_A_.location_;
            Eigen::Vector3d A_transform = test_rot * A + test_t;
            Eigen::Vector3d B           = verify_pair.first.binary_B_.location_;
            Eigen::Vector3d B_transform = test_rot * B + test_t;
            Eigen::Vector3d C           = verify_pair.first.binary_C_.location_;
            Eigen::Vector3d C_transform = test_rot * C + test_t;
            double          dis_A       = (A_transform - verify_pair.second.binary_A_.location_).norm();
            double          dis_B       = (B_transform - verify_pair.second.binary_B_.location_).norm();
            double          dis_C       = (C_transform - verify_pair.second.binary_C_.location_).norm();
            if (dis_A < dis_threshold && dis_B < dis_threshold && dis_C < dis_threshold) {
                vote++;
            }
        }
        vote_list[i] = vote;
    });

    int max_vote_index = 0;
    int max_vote       = 0;
    for (size_t i = 0; i < vote_list.size(); i++) {
        if (max_vote < vote_list[i]) {
            max_vote_index = i;
            max_vote       = vote_list[i];
        }
    }
    if (max_vote >= 4) {
        const auto     &best_pair = candidate_matcher.match_list_[max_vote_index * skip_len];
        Eigen::Matrix3d best_rot;
        Eigen::Vector3d best_t;
        triangle_solver(best_pair, best_t, best_rot);
        relative_pose.first  = best_t;
        relative_pose.second = best_rot;
        for (size_t j = 0; j < candidate_matcher.match_list_.size(); j++) {
            const auto     &verify_pair = candidate_matcher.match_list_[j];
            Eigen::Vector3d A           = verify_pair.first.binary_A_.location_;
            Eigen::Vector3d A_transform = best_rot * A + best_t;
            Eigen::Vector3d B           = verify_pair.first.binary_B_.location_;
            Eigen::Vector3d B_transform = best_rot * B + best_t;
            Eigen::Vector3d C           = verify_pair.first.binary_C_.location_;
            Eigen::Vector3d C_transform = best_rot * C + best_t;
            double          dis_A       = (A_transform - verify_pair.second.binary_A_.location_).norm();
            double          dis_B       = (B_transform - verify_pair.second.binary_B_.location_).norm();
            double          dis_C       = (C_transform - verify_pair.second.binary_C_.location_).norm();
            if (dis_A < dis_threshold && dis_B < dis_threshold && dis_C < dis_threshold) {
                sucess_match_list.push_back(verify_pair);
            }
        }
        verify_score =
            plane_geometric_verify(query_planes, plane_cloud_vec_[candidate_matcher.match_id_.second], relative_pose);
    } else {
        verify_score = -1;
    }
    return;
}

void BtcDescManager::triangle_solver(const std::pair<BTC, BTC> &std_pair, Eigen::Vector3d &t, Eigen::Matrix3d &rot) {
    Eigen::Matrix3d src                          = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d ref                          = Eigen::Matrix3d::Zero();
    src.col(0)                                   = std_pair.first.binary_A_.location_ - std_pair.first.center_;
    src.col(1)                                   = std_pair.first.binary_B_.location_ - std_pair.first.center_;
    src.col(2)                                   = std_pair.first.binary_C_.location_ - std_pair.first.center_;
    ref.col(0)                                   = std_pair.second.binary_A_.location_ - std_pair.second.center_;
    ref.col(1)                                   = std_pair.second.binary_B_.location_ - std_pair.second.center_;
    ref.col(2)                                   = std_pair.second.binary_C_.location_ - std_pair.second.center_;
    Eigen::Matrix3d                   covariance = src * ref.transpose();
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(covariance, Eigen::ComputeThinU | Eigen::ComputeThinV);
    Eigen::Matrix3d                   V = svd.matrixV();
    Eigen::Matrix3d                   U = svd.matrixU();
    rot                                 = V * U.transpose();
    if (rot.determinant() < 0) {
        Eigen::Matrix3d K;
        K << 1, 0, 0, 0, 1, 0, 0, 0, -1;
        rot = V * K * U.transpose();
    }
    t = -rot * std_pair.first.center_ + std_pair.second.center_;
}

double BtcDescManager::plane_geometric_verify(const PlaneCloud::ConstPtr &source_cloud,
                                              const PlaneCloud::ConstPtr &target_cloud,
                                              const LoopTransform        &transform) const {
    Eigen::Vector3d                      t   = transform.first;
    Eigen::Matrix3d                      rot = transform.second;
    pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr kd_tree(new pcl::KdTreeFLANN<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr  input_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    for (size_t i = 0; i < target_cloud->size(); i++) {
        pcl::PointXYZ pi;
        pi.x = target_cloud->points[i].x;
        pi.y = target_cloud->points[i].y;
        pi.z = target_cloud->points[i].z;
        input_cloud->push_back(pi);
    }

    kd_tree->setInputCloud(input_cloud);
    // 创建两个向量，分别存放近邻的索引值、近邻的中心距
    std::vector<int>   pointIdxNKNSearch(1);
    std::vector<float> pointNKNSquaredDistance(1);
    double             useful_match     = 0;
    double             normal_threshold = config_setting_.normal_threshold_;
    double             dis_threshold    = config_setting_.dis_threshold_;
    for (size_t i = 0; i < source_cloud->size(); i++) {
        pcl::PointXYZINormal searchPoint = source_cloud->points[i];
        pcl::PointXYZ        use_search_point;
        use_search_point.x = searchPoint.x;
        use_search_point.y = searchPoint.y;
        use_search_point.z = searchPoint.z;
        Eigen::Vector3d pi(searchPoint.x, searchPoint.y, searchPoint.z);
        pi                 = rot * pi + t;
        use_search_point.x = pi[0];
        use_search_point.y = pi[1];
        use_search_point.z = pi[2];
        Eigen::Vector3d ni(searchPoint.normal_x, searchPoint.normal_y, searchPoint.normal_z);
        ni = rot * ni;
        if (pcl::isFinite(use_search_point) &&
            kd_tree->nearestKSearch(use_search_point, 1, pointIdxNKNSearch, pointNKNSquaredDistance) > 0) {
            pcl::PointXYZINormal nearstPoint = target_cloud->points[pointIdxNKNSearch[0]];
            Eigen::Vector3d      tpi(nearstPoint.x, nearstPoint.y, nearstPoint.z);
            Eigen::Vector3d      tni(nearstPoint.normal_x, nearstPoint.normal_y, nearstPoint.normal_z);
            Eigen::Vector3d      normal_inc     = ni - tni;
            Eigen::Vector3d      normal_add     = ni + tni;
            double               point_to_plane = fabs(tni.transpose() * (pi - tpi));
            if ((normal_inc.norm() < normal_threshold || normal_add.norm() < normal_threshold) &&
                point_to_plane < dis_threshold) {
                useful_match++;
            }
        }
    }
    return useful_match / source_cloud->size();
}
