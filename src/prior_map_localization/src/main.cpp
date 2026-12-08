#include "localization_node.hpp"
#include <memory>
#include <rclcpp/executors/multi_threaded_executor.hpp>

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<LocalizationNode>();
    if (node->initialize() && rclcpp::ok()) {
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 2);
        executor.add_node(node);
        executor.spin();
    }
    rclcpp::shutdown();
}
