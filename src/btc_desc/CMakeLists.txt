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

## 系统依赖
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)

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

add_executable(btc_desc_get_node
    app/btc_desc_get.cpp
    src/btc.cpp
)
target_include_directories(btc_desc_get_node PRIVATE ${BTC_INCLUDE_DIRS})
target_link_libraries(btc_desc_get_node
    utils_lib
    rclcpp::rclcpp
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
    ${CERES_LIBRARIES}
    tbb
)

add_executable(btc_desc_query_node
    app/btc_desc_query.cpp
    src/btc.cpp
)
target_include_directories(btc_desc_query_node PRIVATE ${BTC_INCLUDE_DIRS})
target_link_libraries(btc_desc_query_node
    utils_lib
    rclcpp::rclcpp
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
    ${CERES_LIBRARIES}
    tbb
)

# ROS2 的 ros2 run 只认 install 空间，必须把可执行文件装到 lib/<pkg> 下
install(TARGETS btc_desc_get_node btc_desc_query_node
    RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# launch / config 装到 share/<pkg>，launch 里用 get_package_share_directory 定位
install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME}
)

ament_package()
