#pragma once

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

using OdomType           = nav_msgs::msg::Odometry;
using PointCloudROS2Type = sensor_msgs::msg::PointCloud2;
using Point              = pcl::PointXYZ;
using PointCloud         = pcl::PointCloud<Point>;
using PoseType           = geometry_msgs::msg::PoseWithCovarianceStamped;
