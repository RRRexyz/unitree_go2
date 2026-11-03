#include <rclcpp/rclcpp.hpp>

#include <fstream>
#include <iomanip>
#include <iostream>
#include <pcl/io/pcd_io.h>
#include <set>

#include "btc.h"
#include "utils.h"

int main(int argc, char **argv) {
    // 让终端能输出中文字符
    setlocale(LC_ALL, "");
    setlocale(LC_NUMERIC, "C");
    // 初始化节点
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("btc_desc_get");
    RCLCPP_INFO(node->get_logger(), "BTC描述子提取节点启动！");

    // 读取节点参数
    auto cloud_overlap_thr = node->declare_parameter<double>("cloud_overlap_thr", 0.5);
    auto setting_path      = node->declare_parameter<std::string>("setting_path", "");
    auto pcds_dir          = node->declare_parameter<std::string>("pcds_dir", "");
    auto pose_file         = node->declare_parameter<std::string>("pose_file", "");
    // BTC描述子数据库的落盘路径，留空时默认放在位姿文件所在目录下
    auto btc_db_file = node->declare_parameter<std::string>("btc_db_file", "");
    if (btc_db_file.empty()) {
        const auto split_pos = pose_file.find_last_of('/');
        const auto db_dir    = (split_pos == std::string::npos) ? std::string("") : pose_file.substr(0, split_pos + 1);
        btc_db_file          = db_dir + "btc_db.bin";
    }
    // 数据库已经存在时是否强制丢弃并重新提取
    auto force_rebuild = node->declare_parameter<bool>("force_rebuild", false);
    // 保留该参数以兼容老的参数文件，描述子提取目前并不使用它
    (void)cloud_overlap_thr;

    // 读取描述子提取算法的参数
    ConfigSetting config;
    load_config_setting(setting_path, config);
    RCLCPP_INFO_STREAM(node->get_logger(), "算法参数文件 " << setting_path << " 读取成功");

    // 读取位姿文件，同时获得帧id表
    std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> pose_list;
    std::vector<double>                                      time_list;
    load_evo_pose_with_time(pose_file, pose_list, time_list);
    RCLCPP_INFO_STREAM(node->get_logger(), "成功加载位姿文件：" << pose_file << " 共有 " << time_list.size() << " 帧");

    // 创建BTC描述提取器
    auto btc_manager               = std::make_unique<BtcDescManager>(config);
    btc_manager->print_debug_info_ = true;

    // 判断描述子数据库文件是否已经存在
    const auto db_exists = [](const std::string &file) {
        std::ifstream probe(file, std::ios::binary);
        return probe.is_open();
    };

    // 数据库已经落过盘就直接加载，不必把描述子重新提取一遍
    bool db_loaded = false;
    if (force_rebuild) {
        RCLCPP_WARN(node->get_logger(), "force_rebuild为true，忽略已存在的描述子数据库，重新提取");
    } else if (db_exists(btc_db_file)) {
        const auto load_begin = Clock::now();
        if (!btc_manager->LoadBtcDatabase(btc_db_file)) {
            // 坏文件不应该让节点直接罢工，退化成重新提取，落盘时覆盖它
            RCLCPP_WARN_STREAM(node->get_logger(), "描述子数据库加载失败，改为重新提取：" << btc_db_file);
        } else {
            db_loaded = true;
            // 统计一下库里的帧数与描述子数，顺便确认它和当前数据集是否对得上
            std::size_t              db_btc_num = 0;
            std::set<unsigned short> db_frame_ids;
            for (const auto &position_iter : btc_manager->data_base_) {
                for (const auto &single_std : position_iter.second) {
                    ++db_btc_num;
                    db_frame_ids.insert(single_std.frame_number_);
                }
            }
            const bool has_plane = !btc_manager->plane_cloud_vec_.empty();
            // 有平面点云的库是按帧号稠密存的，缺帧才算库和数据集对不上；老格式只能看描述子覆盖了多少帧
            const std::size_t db_frame_num = has_plane ? btc_manager->plane_cloud_vec_.size() : db_frame_ids.size();
            RCLCPP_INFO_STREAM(node->get_logger(), "已从文件加载描述子数据库：" << btc_db_file << "，耗时 "
                                                                             << elapsed_ms(load_begin) << " ms");
            RCLCPP_INFO_STREAM(node->get_logger(), "数据库中一共 " << db_frame_ids.size() << " 帧，" << db_btc_num
                                                                   << " 个BTC描述子，平面点云 "
                                                                   << btc_manager->plane_cloud_vec_.size() << " 帧");
            if (has_plane) {
                RCLCPP_INFO(node->get_logger(), "描述子与平面点云都已恢复，可以直接用于新帧的回环检测");
            } else {
                RCLCPP_WARN(node->get_logger(),
                            "数据库是老格式，只恢复了描述子、没有平面点云，做不了平面ICP校验，建议force_rebuild重新提取");
            }
            if (db_frame_num != pose_list.size()) {
                RCLCPP_WARN_STREAM(node->get_logger(),
                                   "数据库帧数(" << db_frame_num << ")与位姿文件帧数(" << pose_list.size()
                                                 << ")不一致：如果这是中断后保存的半成品，把force_rebuild置为true重新提取");
            }
        }
    } else {
        RCLCPP_INFO_STREAM(node->get_logger(), "描述子数据库不存在，开始提取：" << btc_db_file);
    }

    if (!db_loaded) {
        // 一个子地图对应一帧点云，按帧号顺序逐个提取BTC描述子并存入data_base_
        std::size_t processed_num = 0;  // 成功处理的帧数，用作帧id以保证与plane_cloud_vec_的下标一致
        std::size_t      read_fail_num = 0;
        std::size_t      empty_num     = 0;
        std::size_t      total_btc_num = 0;
        pcl::PCDReader   reader;
        std::vector<BTC> btcs_vec;
        const auto       total_begin = Clock::now();

        bool finish = false;
        while (rclcpp::ok() && !finish) {
            for (std::size_t submap_id = 0; submap_id < pose_list.size(); ++submap_id) {
                // 收到退出信号时停止提取，已经提取的描述子仍然会落盘
                if (!rclcpp::ok()) {
                    RCLCPP_WARN(node->get_logger(), "收到退出信号，停止提取描述子");
                    break;
                }

                // 1、读取子地图点云：pcds_dir/000000.pcd ...
                const auto        pcd_load_begin = Clock::now();
                std::stringstream ss;
                ss << pcds_dir << "/" << std::setfill('0') << std::setw(6) << submap_id << ".pcd";
                const std::string pcd_file = ss.str();
                auto              cloud    = pcl::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
                if (reader.read(pcd_file, *cloud) == -1) {
                    RCLCPP_ERROR_STREAM(node->get_logger(), "无法读取点云文件 " << pcd_file);
                    ++read_fail_num;
                    continue;
                }
                if (cloud->empty()) {
                    RCLCPP_WARN_STREAM(node->get_logger(), "点云为空，跳过子地图 " << submap_id << "：" << pcd_file);
                    ++empty_num;
                    continue;
                }
                RCLCPP_INFO_STREAM(node->get_logger(), "子地图 " << submap_id << " 点云加载成功，耗时 "
                                                                 << elapsed_ms(pcd_load_begin) << " ms");

                // 2、用位姿把点云从雷达系变换到世界系：p_world = R * p_lidar + t
                const Eigen::Vector3d &translation = pose_list[submap_id].first;
                const Eigen::Matrix3d &rotation    = pose_list[submap_id].second;
                for (auto &point : cloud->points) {
                    const Eigen::Vector3d p_world = rotation * point2vec(point) + translation;
                    point.x                       = p_world[0];
                    point.y                       = p_world[1];
                    point.z                       = p_world[2];
                }

                // 3、提取BTC描述子，GenerateBtcDescs内部会按帧号顺序保存平面点云与二值描述子
                const auto btc_extract_begin = Clock::now();
                btcs_vec.clear();
                btc_manager->GenerateBtcDescs(cloud, static_cast<int>(processed_num), btcs_vec);
                // 4、存入描述子数据库，供后续新帧回环检测使用
                btc_manager->AddBtcDescs(btcs_vec);

                ++processed_num;
                total_btc_num += btcs_vec.size();
                RCLCPP_INFO_STREAM(node->get_logger(), "子地图 " << submap_id << " 描述子提取完成，BTC数量 "
                                                                 << btcs_vec.size() << "，耗时 "
                                                                 << elapsed_ms(btc_extract_begin) << " ms");
            }
            finish = true;
        }

        // 描述子数据库落盘，供后续直接加载，不必重新提取
        // Ctrl-C后进程可能已经进入退出流程，这里用std::cout保证结果一定能打出来
        const auto save_begin = Clock::now();
        if (!btc_manager->SaveBtcDatabase(btc_db_file)) {
            std::cout << "[Error] 描述子数据库保存失败：" << btc_db_file << std::endl;
            rclcpp::shutdown();
            return 1;
        }
        std::cout << "[Info] 描述子数据库已保存：" << btc_db_file << "，耗时 " << elapsed_ms(save_begin) << " ms"
                  << std::endl;
        std::cout << "[Info] 描述子提取结束：成功 " << processed_num << " 帧，共 " << total_btc_num
                  << " 个BTC描述子，读取失败 " << read_fail_num << " 帧，点云为空 " << empty_num << " 帧，总耗时 "
                  << elapsed_ms(total_begin) / 1000.0 << " s" << std::endl;
    }
    rclcpp::shutdown();
    return 0;
}
