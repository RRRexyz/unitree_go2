#include <memory>
#include <string>

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace {
using CloudMessage = sensor_msgs::msg::PointCloud2;

bool publish_prior_map(rclcpp::Node& node, rclcpp::Publisher<CloudMessage>& publisher) {
    const auto path      = node.declare_parameter<std::string>("prior_map_path", "");
    const auto map_frame = node.declare_parameter<std::string>("map_frame", "map");
    auto map             = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    if (path.empty() || pcl::io::loadPCDFile(path, *map) < 0 || map->empty()) {
        RCLCPP_ERROR(node.get_logger(), "无法读取有效的先验地图 '%s'", path.c_str());
        return false;
    }

    // 降低 RViz 的传输和渲染负载，仅对显示用的地图降采样。
    constexpr float voxel_size = 0.50F;
    pcl::VoxelGrid<pcl::PointXYZ> filter;
    filter.setLeafSize(voxel_size, voxel_size, voxel_size);
    filter.setInputCloud(map);
    pcl::PointCloud<pcl::PointXYZ> display_cloud;
    filter.filter(display_cloud);
    if (display_cloud.empty()) {
        RCLCPP_ERROR(node.get_logger(), "先验地图 '%s' 降采样后没有可显示的点", path.c_str());
        return false;
    }

    CloudMessage message;
    pcl::toROSMsg(display_cloud, message);
    message.header.frame_id = map_frame;
    message.header.stamp = builtin_interfaces::msg::Time{};
    publisher.publish(message);
    RCLCPP_INFO(node.get_logger(), "已发布先验地图 '%s' (%zu 点)", path.c_str(), display_cloud.size());
    return true;
}
}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<rclcpp::Node>("prior_map_display");
    const auto publisher = node->create_publisher<CloudMessage>("/prior_map", rclcpp::QoS(1).transient_local());
    const bool published = publish_prior_map(*node, *publisher);
    if (published) {
        rclcpp::spin(node);
    }
    rclcpp::shutdown();
    return published ? 0 : 1;
}
