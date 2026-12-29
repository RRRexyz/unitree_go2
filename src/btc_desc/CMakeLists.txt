cmake_minimum_required(VERSION 3.5)
project(btc_desc)

## Compile as C++17（std::execution、pcl::make_shared 都需要它）
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 17)

# colcon 默认就按 Release 构建；这里只给「直接 cmake 配置且没指定 build type」兜底。
# 不再无条件 SET(CMAKE_BUILD_TYPE Release)，否则 colcon --cmake-args -DCMAKE_BUILD_TYPE=Debug 会被覆盖。
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE "Release")
endif()

# 内存问题检测开关：默认关闭，不影响日常构建
# 开启：colcon build --packages-select btc_desc --cmake-args -DBTC_SANITIZER=address,undefined
# 关闭：colcon build --packages-select btc_desc --cmake-args -DBTC_SANITIZER=
# 可选值：address / undefined / address,undefined / thread，其中 thread 与 address 互斥（TSan 要单独构建一次）
set(BTC_SANITIZER "" CACHE STRING "Sanitizers for the btc_desc targets, empty means disabled")
if(BTC_SANITIZER)
    if(BTC_SANITIZER MATCHES "thread" AND BTC_SANITIZER MATCHES "address")
        message(FATAL_ERROR "BTC_SANITIZER: thread 和 address 不能同时开启，TSan 需要单独构建一次")
    endif()
    message(STATUS "btc_desc: sanitizer 已开启 -> ${BTC_SANITIZER}")
    set(SANITIZER_FLAGS "-fsanitize=${BTC_SANITIZER} -fno-omit-frame-pointer -g")
    if(BTC_SANITIZER MATCHES "undefined")
        # UBSan 默认报出后继续跑，这里让它直接停下，方便拿到第一处问题的调用栈
        set(SANITIZER_FLAGS "${SANITIZER_FLAGS} -fno-sanitize-recover=undefined")
    endif()
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${SANITIZER_FLAGS}")
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${SANITIZER_FLAGS}")
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -fsanitize=${BTC_SANITIZER}")
    # -O3 会把调用栈内联掉，sanitizer 下换成 -O1，报告才能对得上源码行
    string(REPLACE "-O3" "-O1" CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE}")
    string(REPLACE "-O2" "-O1" CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE}")
endif()

## ROS2 依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(fast_robust_icp REQUIRED)
find_package(fast_lio REQUIRED)
find_package(prior_map_localization REQUIRED)

## 系统依赖
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)
find_package(OpenMP REQUIRED)
find_package(Threads REQUIRED)

set(BTC_INCLUDE_DIRS
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${PCL_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
    ${CERES_INCLUDE_DIRS}
)

# utils.cpp 只用 Eigen / PCL，不依赖 rclcpp，单独编成库给两个节点共用
add_library(utils_lib STATIC src/utils.cpp)
target_include_directories(utils_lib PUBLIC ${BTC_INCLUDE_DIRS})
target_link_libraries(utils_lib PUBLIC ${PCL_LIBRARIES} Eigen3::Eigen)

add_library(btc_core STATIC src/btc.cpp)
target_include_directories(btc_core PUBLIC ${BTC_INCLUDE_DIRS})
target_link_libraries(btc_core PUBLIC
    utils_lib
    rclcpp::rclcpp
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
    ${CERES_LIBRARIES}
    tbb
)

add_executable(btc_desc_get_node app/btc_desc_get.cpp)
add_executable(btc_desc_query_node app/btc_desc_query.cpp)
target_link_libraries(btc_desc_get_node PRIVATE btc_core)
target_link_libraries(btc_desc_query_node PRIVATE btc_core)

add_library(btc_relocalizer STATIC src/btc_relocalizer.cpp)
ament_target_dependencies(btc_relocalizer
    builtin_interfaces sensor_msgs nav_msgs geometry_msgs fast_robust_icp
)
target_link_libraries(btc_relocalizer btc_core Eigen3::Eigen OpenMP::OpenMP_CXX Threads::Threads)

add_executable(btc_relocalization_node app/btc_relocalization_node.cpp)
ament_target_dependencies(btc_relocalization_node rclcpp diagnostic_msgs fast_lio prior_map_localization)
target_link_libraries(btc_relocalization_node btc_relocalizer)

# ROS2 的 ros2 run 只认 install 空间，必须把可执行文件装到 lib/<pkg> 下
install(TARGETS btc_desc_get_node btc_desc_query_node btc_relocalization_node
    RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# launch / config 装到 share/<pkg>，launch 里用 get_package_share_directory 定位
install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_btc_query test/test_btc_query.cpp)
    target_link_libraries(test_btc_query btc_core)
    ament_add_gtest(test_relocalizer test/test_relocalizer.cpp)
    target_link_libraries(test_relocalizer btc_relocalizer)
endif()

ament_package()
