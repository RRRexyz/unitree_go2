
#ifndef UTILS_H
#define UTILS_H
#include <pcl/common/io.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <chrono>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

void load_pose_with_time(const std::string &                                       pose_file,
                         std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> &pose_list,
                         std::vector<double> &                                     time_list);

void load_evo_pose_with_time(const std::string &                                       pose_file,
                             std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> &pose_list,
                             std::vector<double> &                                     time_list);

void load_cu_pose_with_time(const std::string &                                       pose_file,
                            std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> &pose_list,
                            std::vector<double> &                                     time_list);

void load_pose_with_frame(const std::string &                                       pose_file,
                          std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> &pose_list,
                          std::vector<int> &                                        frame_number_list);

int findPoseIndexUsingTime(std::vector<double> &time_list, double &time);

pcl::PointXYZI vec2point(const Eigen::Vector3d &vec);
// Eigen::Vector3d point2vec(const pcl::PointXYZI &pi);

Eigen::Vector3d normal2vec(const pcl::PointXYZINormal &pi);

template <typename T>
Eigen::Vector3d point2vec(const T &pi) {
    Eigen::Vector3d vec(pi.x, pi.y, pi.z);
    return vec;
}

double time_inc(std::chrono::_V2::system_clock::time_point &t_end, std::chrono::_V2::system_clock::time_point &t_begin);

double calc_overlap(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud1,
                    const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud2,
                    double                                      dis_threshold);

double calc_overlap(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud1,
                    const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud2,
                    double                                      dis_threshold,
                    int                                         skip_num);

// ---------------------------------------------------------------------------
// 计时
//
// std::chrono 的类型名写全了很长（std::chrono::steady_clock::time_point），在任何一处计时里
// 都会把真正的意图埋掉，所以统一在这里起短名字；下面各个阶段只写 Clock::now() /
// TimePoint / elapsed_ms(...)，读起来就是「量了多久」。
//
// 用 steady_clock（单调递增，不受系统时间调整影响）而不是 system_clock：这里量的全是耗时，
// 不关心墙上时间。
// ---------------------------------------------------------------------------

/// 计时用的时钟
using Clock = std::chrono::steady_clock;

/// 计时用的时间点（配合 Clock::now() 使用）
using TimePoint = Clock::time_point;

/// 浮点毫秒：便于直接打印小数（整数毫秒在 Debug 下大多会变成 0）
using Milliseconds = std::chrono::duration<double, std::milli>;

/// @brief 从 begin 到现在过了多少毫秒。
///
/// 取「到现在」而不是「两个时间点之间」：调用处几乎总是「开始时记一个点，结束时量一下」，
/// 这样只传一个参数，也不会把 begin / end 写反。
///
/// @param begin 起始时间点（由 Clock::now() 取得）
/// @return 距今的毫秒数（浮点）
inline double elapsed_ms(TimePoint begin) {
    return Milliseconds(Clock::now() - begin).count();
}

/// @brief 两个时间点之间有多少毫秒（不便用 elapsed_ms 的场合，比如已经拿到了两个点）
/// @param begin 起始时间点
/// @param end 结束时间点
/// @return 两个时间点之间的毫秒数（浮点）
inline double elapsed_ms(TimePoint begin, TimePoint end) {
    return Milliseconds(end - begin).count();
}

#endif