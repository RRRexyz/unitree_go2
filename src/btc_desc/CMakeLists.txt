cmake_minimum_required(VERSION 3.0.2)
project(btc_desc)

## Compile as C++17, supported in ROS Kinetic and newer
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 17)
SET(CMAKE_BUILD_TYPE "Release")
#SET(CMAKE_CXX_FLAGS_DEBUG "$ENV{CXXFLAGS} -O0 -Wall -g -ggdb")
#SET(CMAKE_CXX_FLAGS_RELEASE "$ENV{CXXFLAGS} -O3 -Wall")

# 内存问题检测开关：默认关闭，不影响日常构建
# 开启：catkin build btc_desc --cmake-args -DBTC_SANITIZER=address,undefined
# 关闭：catkin build btc_desc --cmake-args -DBTC_SANITIZER=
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
## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
    cv_bridge
    pcl_conversions
    pcl_ros
    roscpp
    sensor_msgs
    std_msgs
    tf_conversions
)

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Threads)
find_package(Ceres REQUIRED)

catkin_package(
    CATKIN_DEPENDS roscpp rospy std_msgs
)

include_directories(
    include
    ${catkin_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
)

add_library(utils_lib src/utils.cpp)


add_executable(btc_desc_get_node
    app/btc_desc_get.cpp
    src/btc.cpp
)
target_link_libraries(btc_desc_get_node
    ${catkin_LIBRARIES}
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
    ${CERES_LIBRARIES}
    tbb
    utils_lib
)

add_executable(btc_desc_query_node
    app/btc_desc_query.cpp
    src/btc.cpp
)
target_link_libraries(btc_desc_query_node
    ${catkin_LIBRARIES}
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
    ${CERES_LIBRARIES}
    tbb
    utils_lib
)
