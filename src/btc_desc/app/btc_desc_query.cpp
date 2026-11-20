#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>

#include <Eigen/Geometry>
#include <pcl/io/pcd_io.h>

#include "btc.h"
#include "utils.h"

namespace {
// candidate_selector counts the votes of every candidate frame in a fixed array
// of 20000 entries, so the frame number of the database has to stay below it
constexpr std::size_t kMaxDbFrameNum = 20000;
constexpr double      kRadToDeg      = 180.0 / M_PI;

// no_pose 模式没有位姿文件的行数可当循环上界，只能从点云目录推导帧数。
// 这里取 %06d.pcd 的最大序号加一，而不是「从 000000 起的连续前缀」：中间断一帧时
// 主循环还能按既有的「读不到就跳过」继续后面的帧，不会静默截断整条序列。
bool scan_query_frames(const std::string &dir, std::size_t &frame_num, std::size_t &file_num) {
    frame_num = 0;
    file_num  = 0;
    std::error_code                     ec;
    std::filesystem::directory_iterator it(dir, ec);
    if (ec) {
        return false;
    }
    const std::filesystem::directory_iterator end;
    std::size_t                               max_index = 0;
    while (it != end) {
        const std::filesystem::directory_entry &entry = *it;
        std::error_code                          entry_ec;
        if (entry.is_regular_file(entry_ec) && !entry_ec) {
            const std::string name = entry.path().filename().string();
            // 只认 6 位数字 + .pcd，和主循环拼 %06d.pcd 的约定保持一致
            const bool frame_name = name.size() == 10 &&
                                    std::all_of(name.begin(), name.begin() + 6, [](unsigned char c) {
                                        return std::isdigit(c) != 0;
                                    }) &&
                                    name.compare(6, 4, ".pcd") == 0;
            if (frame_name) {
                const std::size_t index = static_cast<std::size_t>(std::stoul(name.substr(0, 6)));
                max_index               = std::max(max_index, index);
                ++file_num;
            }
        }
        it.increment(ec);
        if (ec) {
            // 目录项读失败时停在已扫到的部分，缺的帧由主循环按跳过处理
            break;
        }
    }
    frame_num = (file_num == 0) ? 0 : max_index + 1;
    return true;
}
}  // namespace

int main(int argc, char **argv) {
    // 让终端能输出中文字符
    setlocale(LC_ALL, "");
    setlocale(LC_NUMERIC, "C");
    // 初始化节点
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("btc_desc_query");
    RCLCPP_INFO(node->get_logger(), "BTC描述子回环查询节点启动！");

    // 读取节点参数
    auto setting_path    = node->declare_parameter<std::string>("setting_path", "");
    auto btc_db_file     = node->declare_parameter<std::string>("btc_db_file", "");
    auto query_pcds_dir  = node->declare_parameter<std::string>("query_pcds_dir", "");
    auto query_pose_file = node->declare_parameter<std::string>("query_pose_file", "");
    // no_pose 模式：查询帧没有位姿（重定位粗匹配），不读位姿文件，按点云目录推导帧数后
    // 一律用恒等位姿，点云保持雷达系不变，检索得到的变换就是 T_map<-lidar
    auto no_pose = node->declare_parameter<bool>("no_pose", true);
    // 候选过滤的帧号间隔：只接受与查询帧号相差超过该值的库帧。查询帧号接在库尾之后，
    // 所以 -1 表示沿用 config 的值；跨序列重定位时置 0 可以关掉这个过滤
    auto skip_near_num = node->declare_parameter<int>("skip_near_num", -1);
    // 回环结果的落盘路径，留空时默认放在查询位姿文件所在目录下；
    // no_pose 模式下没有位姿文件，改放到查询点云目录的上一级
    auto output_csv = node->declare_parameter<std::string>("output_csv", "");
    if (output_csv.empty()) {
        std::string anchor = query_pose_file;
        if (no_pose) {
            anchor = query_pcds_dir;
            while (anchor.size() > 1 && anchor.back() == '/') {
                anchor.pop_back();
            }
        }
        const auto split_pos = anchor.find_last_of('/');
        const auto csv_dir =
            (split_pos == std::string::npos) ? std::string("") : anchor.substr(0, split_pos + 1);
        output_csv = csv_dir + "loop_result.csv";
    }

    // 读取描述子检索与平面校验的参数
    ConfigSetting config;
    load_config_setting(setting_path, config);
    RCLCPP_INFO_STREAM(node->get_logger(), "算法参数文件 " << setting_path << " 读取成功");
    if (skip_near_num >= 0) {
        config.skip_near_num_ = skip_near_num;
        RCLCPP_INFO_STREAM(node->get_logger(), "skip_near_num 覆盖为 " << skip_near_num << "（不再使用算法参数文件里的值）");
    }

    // 读取查询序列的位姿，查询帧的点云用它变换到世界系。
    // no_pose 模式下不读位姿，帧数由点云文件的序号推导，位姿一律取恒等（点云不做变换）
    std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> pose_list;
    std::vector<double>                                      time_list;
    if (no_pose) {
        if (!query_pose_file.empty()) {
            RCLCPP_WARN_STREAM(node->get_logger(), "no_pose 为 true，忽略查询位姿文件：" << query_pose_file);
        }
        std::size_t frame_num = 0;
        std::size_t file_num  = 0;
        if (!scan_query_frames(query_pcds_dir, frame_num, file_num)) {
            RCLCPP_ERROR_STREAM(node->get_logger(), "无法扫描查询点云目录：" << query_pcds_dir);
            rclcpp::shutdown();
            return 1;
        }
        if (frame_num == 0) {
            RCLCPP_ERROR_STREAM(node->get_logger(),
                                "查询点云目录下没有 %06d.pcd 文件，无法查询：" << query_pcds_dir);
            rclcpp::shutdown();
            return 1;
        }
        // 帧号要写进 unsigned short，超过上限时后面的检查也会失败，这里先挡掉，
        // 免得一个序号异常大的文件让下面的 pose_list 白分配一大片内存
        if (frame_num > 0xFFFFu) {
            RCLCPP_ERROR_STREAM(node->get_logger(), "查询点云的最大序号推导出 " << frame_num << " 帧，超过查询帧号上限");
            rclcpp::shutdown();
            return 1;
        }
        pose_list.assign(frame_num, {Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity()});
        RCLCPP_INFO_STREAM(node->get_logger(), "no_pose 模式：不使用位姿，查询点云目录下共 " << file_num
                                                                                           << " 个PCD，按最大序号推导出 "
                                                                                           << frame_num
                                                                                           << " 帧，全部使用恒等位姿");
        if (file_num != frame_num) {
            RCLCPP_WARN_STREAM(node->get_logger(), "查询帧序号有缺口：按最大序号应有 " << frame_num << " 帧，实际只有 "
                                                                                    << file_num
                                                                                    << " 个PCD，缺口帧会被跳过");
        }
    } else {
        load_evo_pose_with_time(query_pose_file, pose_list, time_list);
        RCLCPP_INFO_STREAM(node->get_logger(), "成功加载查询位姿文件：" << query_pose_file << " 共有 "
                                                                        << pose_list.size() << " 帧");
        if (pose_list.empty()) {
            RCLCPP_ERROR(node->get_logger(), "查询位姿文件为空，无法查询");
            rclcpp::shutdown();
            return 1;
        }
    }

    // 创建描述子检索器并加载数据库，查询过程只读数据库，不往里加描述子
    auto btc_manager               = std::make_unique<BtcDescManager>(config);
    btc_manager->print_debug_info_ = false;
    const auto load_begin          = Clock::now();
    if (!btc_manager->LoadBtcDatabase(btc_db_file)) {
        RCLCPP_ERROR_STREAM(node->get_logger(), "描述子数据库加载失败：" << btc_db_file);
        rclcpp::shutdown();
        return 1;
    }
    const std::size_t db_frame_num = btc_manager->plane_cloud_vec_.size();
    RCLCPP_INFO_STREAM(node->get_logger(), "已加载描述子数据库：" << btc_db_file << "，共 " << db_frame_num << " 帧，耗时 "
                                                                  << elapsed_ms(load_begin) << " ms");
    // 老格式的库只存描述子，没有平面点云就没法做几何校验，结果是不可信的
    if (db_frame_num == 0) {
        RCLCPP_ERROR(node->get_logger(),
                     "数据库里没有平面点云（老格式），做不了平面ICP校验，请用btc_desc_get节点加force_rebuild重建数据库");
        rclcpp::shutdown();
        return 1;
    }
    if (db_frame_num > kMaxDbFrameNum) {
        RCLCPP_ERROR_STREAM(node->get_logger(), "数据库帧数 " << db_frame_num << " 超过检索上限 " << kMaxDbFrameNum);
        rclcpp::shutdown();
        return 1;
    }
    // 查询帧号接在库的最后一帧之后，搜索时靠帧号差过滤掉时间上太近的候选
    const int id0 = static_cast<int>(db_frame_num);
    if (static_cast<std::size_t>(id0) + pose_list.size() > 0xFFFFu) {
        RCLCPP_ERROR_STREAM(node->get_logger(), "查询帧号超过描述子能记录的上限：" << id0 << " + " << pose_list.size());
        rclcpp::shutdown();
        return 1;
    }

    std::ofstream csv(output_csv, std::ios::trunc);
    if (!csv.is_open()) {
        RCLCPP_ERROR_STREAM(node->get_logger(), "无法写入回环结果文件：" << output_csv);
        rclcpp::shutdown();
        return 1;
    }
    csv << "query_id,cand_id,score,tx,ty,tz,yaw,qx,qy,qz,qw" << std::endl;
    csv << std::fixed << std::setprecision(6);

    pcl::PCDReader   reader;
    std::vector<BTC> btcs_vec;
    std::size_t      valid_query_num = 0;
    std::size_t      hit_num         = 0;
    std::size_t      read_fail_num   = 0;
    std::size_t      empty_cloud_num = 0;
    std::size_t      empty_std_num   = 0;
    double           total_query_ms  = 0.0;
    const auto       total_begin     = Clock::now();

    for (std::size_t query_id = 0; query_id < pose_list.size(); ++query_id) {
        // 收到退出信号时停止查询，已经写出的结果保留
        if (!rclcpp::ok()) {
            RCLCPP_WARN(node->get_logger(), "收到退出信号，停止查询");
            break;
        }
        if (query_id % 100 == 0) {
            RCLCPP_INFO_STREAM(node->get_logger(), "查询进度 " << query_id << "/" << pose_list.size());
        }

        // 1、读取查询帧点云：query_pcds_dir/000000.pcd ...
        std::stringstream ss;
        ss << query_pcds_dir << "/" << std::setfill('0') << std::setw(6) << query_id << ".pcd";
        const std::string pcd_file = ss.str();
        auto              cloud    = pcl::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
        if (reader.read(pcd_file, *cloud) == -1) {
            RCLCPP_ERROR_STREAM(node->get_logger(), "无法读取查询点云文件 " << pcd_file);
            ++read_fail_num;
            continue;
        }
        if (cloud->empty()) {
            RCLCPP_WARN_STREAM(node->get_logger(), "查询点云为空，跳过帧 " << query_id << "：" << pcd_file);
            ++empty_cloud_num;
            continue;
        }

        // 2、用位姿把点云从雷达系变换到世界系：p_world = R * p_lidar + t
        const Eigen::Vector3d &translation = pose_list[query_id].first;
        const Eigen::Matrix3d &rotation    = pose_list[query_id].second;
        for (auto &point : cloud->points) {
            const Eigen::Vector3d p_world = rotation * point2vec(point) + translation;
            point.x                       = p_world[0];
            point.y                       = p_world[1];
            point.z                       = p_world[2];
        }

        // 3、提取查询帧的描述子，帧号接在数据库之后；平面点云由GenerateBtcDescs存到库尾，供校验使用
        const auto query_begin = Clock::now();
        btcs_vec.clear();
        btc_manager->GenerateBtcDescs(cloud, id0 + static_cast<int>(query_id), btcs_vec);
        if (btcs_vec.empty()) {
            RCLCPP_WARN_STREAM(node->get_logger(), "查询帧 " << query_id << " 没有提取到描述子，跳过");
            ++empty_std_num;
            continue;
        }

        // 4、在数据库里检索回环，只读不写
        std::pair<int, double>                      loop_result(-1, 0.0);
        std::pair<Eigen::Vector3d, Eigen::Matrix3d> loop_transform;
        std::vector<std::pair<BTC, BTC>>            loop_std_pair;
        btc_manager->SearchLoop(btcs_vec, loop_result, loop_transform, loop_std_pair);

        const double query_ms = elapsed_ms(query_begin);
        total_query_ms += query_ms;
        ++valid_query_num;

        if (loop_result.first >= 0) {
            // 库内点云已在 map 系。此变换把参与检索的查询点云变到 map 系。
            // no_pose=true 时查询点云保持雷达系，输出即 T_map<-lidar。
            const double tx  = loop_transform.first[0];
            const double ty  = loop_transform.first[1];
            const double tz  = loop_transform.first[2];
            const double yaw = std::atan2(loop_transform.second(1, 0), loop_transform.second(0, 0)) * kRadToDeg;
            const Eigen::Quaterniond quaternion = Eigen::Quaterniond(loop_transform.second).normalized();
            ++hit_num;
            RCLCPP_INFO_STREAM(node->get_logger(), "查询帧 " << query_id << " 命中候选帧 " << loop_result.first << "，得分 "
                                                             << loop_result.second << "，相对平移 [" << tx << ", "
                                                             << ty << ", " << tz << "]，航向差 " << yaw << " deg，耗时 "
                                                             << query_ms << " ms");
            csv << query_id << "," << loop_result.first << "," << loop_result.second << "," << tx << "," << ty << ","
                << tz << "," << yaw << "," << quaternion.x() << "," << quaternion.y() << "," << quaternion.z() << ","
                << quaternion.w() << '\n';
        }
    }
    csv.close();

    // 进程可能已经进入退出流程，这里用std::cout保证结果一定能打出来
    const double total_s = elapsed_ms(total_begin) / 1000.0;
    std::cout << "[Info] 回环查询结束：有效查询 " << valid_query_num << " 帧，命中 " << hit_num << " 帧，读取失败 "
              << read_fail_num << " 帧，点云为空 " << empty_cloud_num << " 帧，无描述子 " << empty_std_num << " 帧"
              << std::endl;
    if (valid_query_num > 0) {
        std::cout << "[Info] 平均单帧查询耗时 " << total_query_ms / valid_query_num << " ms，总耗时 " << total_s << " s"
                  << std::endl;
    }
    std::cout << "[Info] 回环结果已写入：" << output_csv << std::endl;
    rclcpp::shutdown();
    return 0;
}
