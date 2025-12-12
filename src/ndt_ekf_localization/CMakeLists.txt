cmake_minimum_required(VERSION 3.8)
project(ndt_ekf_localization)

# Compiler settings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(Eigen3 REQUIRED)

# Include directories
include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

# Dependencies list
set(dependencies
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions
  pcl_ros
)

# Map loader node
add_executable(map_loader_node src/map_loader_node.cpp)
ament_target_dependencies(map_loader_node ${dependencies})
target_link_libraries(map_loader_node ${PCL_LIBRARIES})

# Pose relay node (optional utility)
add_executable(pose_relay_node src/pose_relay_node.cpp)
ament_target_dependencies(pose_relay_node ${dependencies})

# Localization monitor node
add_executable(localization_monitor src/localization_monitor.cpp)
ament_target_dependencies(localization_monitor ${dependencies})

# Install executables
install(TARGETS
  map_loader_node
  pose_relay_node
  localization_monitor
  DESTINATION lib/${PROJECT_NAME}
)

# Install Python scripts
install(PROGRAMS
  scripts/gt_publisher_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install directories
install(DIRECTORY
  launch
  config
  rviz
  DESTINATION share/${PROJECT_NAME}
)

# Install maps directory (empty, for user data)
install(DIRECTORY maps/
  DESTINATION share/${PROJECT_NAME}/maps
)

# Testing
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
