cmake_minimum_required(VERSION 3.5)
project(fast_robust_icp)

## 编译数据库：给 clangd / IDE 用（仓库根部有 merge_compile_commands.py 负责合并）
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# colcon 默认按 Release 构建；这里只给「直接 cmake 配置且没指定 build type」兜底。
# 上游代码在 -O0 下也能跑，但 ICP 迭代很吃性能，默认还是 Release。
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE "Release")
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)

## 算法核心库：只依赖 Eigen + OpenMP，不含任何 ROS 代码，方便单独复用/测试
add_library(fast_robust_icp_core STATIC
    src/registration.cpp
    src/pcd_io.cpp
    src/kdtree_index.cpp
    src/normal_estimation.cpp
    src/relocalization.cpp)
target_include_directories(fast_robust_icp_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_link_libraries(fast_robust_icp_core PUBLIC Eigen3::Eigen OpenMP::OpenMP_CXX)
target_compile_features(fast_robust_icp_core PUBLIC cxx_std_14)

## 节点：参数全部来自 launch / 命令行，内部只做点云转换与调度
add_executable(fricp_node src/fricp_node.cpp)
target_link_libraries(fricp_node fast_robust_icp_core)
ament_target_dependencies(fricp_node
    rclcpp
    rcl_interfaces
    sensor_msgs
    geometry_msgs
    std_srvs
)

## 回环结果 -> 精配准批处理节点（读 loop_result.csv，逐帧输出精配准位姿）
add_executable(fricp_reloc_node src/fricp_reloc_node.cpp)
target_link_libraries(fricp_reloc_node fast_robust_icp_core)
ament_target_dependencies(fricp_reloc_node
    rclcpp
    rcl_interfaces
)

install(TARGETS fricp_node fricp_reloc_node
    DESTINATION lib/${PROJECT_NAME})
install(TARGETS fast_robust_icp_core
    ARCHIVE DESTINATION lib)
install(DIRECTORY include/
    DESTINATION include)
install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME})
install(DIRECTORY data
    DESTINATION share/${PROJECT_NAME})
install(FILES README.md LICENSE
    DESTINATION share/${PROJECT_NAME})

## 把核心库导出给别的包用（例如以后写一个纯离线对比工具）
ament_export_include_directories(include)
ament_export_libraries(fast_robust_icp_core)
ament_export_dependencies(Eigen3 OpenMP)

ament_package()
