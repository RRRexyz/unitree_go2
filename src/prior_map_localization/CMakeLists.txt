cmake_minimum_required(VERSION 3.5)
project(prior_map_localization)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14, 这里我们用C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(geometry_msgs REQUIRED)
find_package(OpenMP REQUIRED)
find_package(fast_robust_icp REQUIRED)

include_directories(include/prior_map_localization)

add_executable(prior_map_localization_node
  src/main.cpp
  src/localization_node.cpp
  src/global_localization.cpp
)
ament_target_dependencies(prior_map_localization_node
  rclcpp
  nav_msgs
  sensor_msgs
  geometry_msgs
  tf2_eigen
  tf2_ros
  fast_robust_icp
)
target_link_libraries(prior_map_localization_node 
  ${PCL_LIBRARIES} 
  Eigen3::Eigen
  OpenMP::OpenMP_CXX
)
target_compile_definitions(prior_map_localization_node PRIVATE
    PROJECT_ROOT_DIR="${PROJECT_SOURCE_DIR}"
)

install(
  TARGETS prior_map_localization_node 
  DESTINATION lib/${PROJECT_NAME})
install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
