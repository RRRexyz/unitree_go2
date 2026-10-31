#include <ros/ros.h>

#include <iomanip>
#include <iostream>
#include <pcl/io/pcd_io.h>

#include "btc.h"
#include "utils.h"

int main(int argc, char **argv) {
    // 让终端能输出中文字符
    setlocale(LC_ALL, "");
    setlocale(LC_NUMERIC, "C");
    // 初始化节点
    ros::init(argc, argv, "loop_detection");
    ROS_INFO("回环检测节点启动！");
    ros::NodeHandle nh;

    // 读取rosparam
    auto cloud_overlap_thr = nh.param<double>("cloud_overlap_thr", 0.5);
    auto setting_path      = nh.param<std::string>("setting_path", "");
    auto pcds_dir          = nh.param<std::string>("pcds_dir", "");
    auto pose_file         = nh.param<std::string>("pose_file", "");
    // BTC描述子数据库的落盘路径，留空时默认放在位姿文件所在目录下
    auto btc_db_file = nh.param<std::string>("btc_db_file", "");
    if (btc_db_file.empty()) {
        const auto split_pos = pose_file.find_last_of('/');
        const auto db_dir    = (split_pos == std::string::npos) ? std::string("") : pose_file.substr(0, split_pos + 1);
        btc_db_file          = db_dir + "btc_db.bin";
    }

    // 读取回环检测算法的参数
    ConfigSetting config;
    load_config_setting(setting_path, config);
    ROS_INFO_STREAM("算法参数文件 " << setting_path << " 读取成功");

    // 读取位姿文件，同时获得帧id表
    std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> pose_list;
    std::vector<double>                                      time_list;
    load_evo_pose_with_time(pose_file, pose_list, time_list);
    ROS_INFO_STREAM("成功加载位姿文件：" << pose_file << " 共有 " << time_list.size() << " 帧");

    // 创建BTC描述提取器
    auto btc_manager               = std::make_unique<BtcDescManager>(config);
    btc_manager->print_debug_info_ = true;

    // 一个子地图对应一帧点云，按帧号顺序逐个提取BTC描述子并存入data_base_
    std::size_t    processed_num = 0;  // 成功处理的帧数，用作帧id以保证与plane_cloud_vec_的下标一致
    std::size_t    read_fail_num = 0;
    std::size_t    empty_num     = 0;
    std::size_t    total_btc_num = 0;
    pcl::PCDReader reader;
    std::vector<BTC> btcs_vec;
    const auto       total_begin = Clock::now();

    bool finish = false;
    while (ros::ok() && !finish) {
        for (std::size_t submap_id = 0; submap_id < pose_list.size(); ++submap_id) {
            // 收到退出信号时停止提取，已经提取的描述子仍然会落盘
            if (!ros::ok()) {
                ROS_WARN("收到退出信号，停止提取描述子");
                break;
            }

            // 1、读取子地图点云：pcds_dir/000000.pcd ...
            std::stringstream ss;
            ss << pcds_dir << "/" << std::setfill('0') << std::setw(6) << submap_id << ".pcd";
            const std::string pcd_file = ss.str();
            pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
            if (reader.read(pcd_file, *cloud) == -1) {
                ROS_ERROR_STREAM("Couldn't read file " << pcd_file);
                ++read_fail_num;
                continue;
            }
            if (cloud->empty()) {
                ROS_WARN_STREAM("点云为空，跳过子地图 " << submap_id << "：" << pcd_file);
                ++empty_num;
                continue;
            }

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
            const auto t_begin = Clock::now();
            btcs_vec.clear();
            btc_manager->GenerateBtcDescs(cloud, static_cast<int>(processed_num), btcs_vec);
            // 4、存入描述子数据库，供后续新帧回环检测使用
            btc_manager->AddBtcDescs(btcs_vec);

            ++processed_num;
            total_btc_num += btcs_vec.size();
            ROS_INFO_STREAM("子地图 " << submap_id << " 描述子提取完成，BTC数量 " << btcs_vec.size() << "，耗时 "
                                      << elapsed_ms(t_begin) << " ms");
        }
        finish = true;
    }

    // 描述子数据库落盘，供后续直接加载，不必重新提取
    // Ctrl-C后ros::ok()为false，rosconsole已经被关闭，所以这里用std::cout保证退出时也能看到结果
    const auto save_begin = Clock::now();
    if (!btc_manager->SaveBtcDatabase(btc_db_file)) {
        std::cout << "[Error] 描述子数据库保存失败：" << btc_db_file << std::endl;
        return 1;
    }
    std::cout << "[Info] 描述子数据库已保存：" << btc_db_file << "，耗时 " << elapsed_ms(save_begin) << " ms"
              << std::endl;
    std::cout << "[Info] 描述子提取结束：成功 " << processed_num << " 帧，共 " << total_btc_num << " 个BTC描述子，读取失败 "
              << read_fail_num << " 帧，点云为空 " << empty_num << " 帧，总耗时 " << elapsed_ms(total_begin) / 1000.0
              << " s" << std::endl;
    return 0;
}
