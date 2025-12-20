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
find_package(OpenMP REQUIRED)
find_package(ndt_omp REQUIRED)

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
  ndt_omp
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

# NDT scan-to-scan node
add_executable(ndt_scan_to_scan_node src/ndt_scan_to_scan_node.cpp)
ament_target_dependencies(ndt_scan_to_scan_node ${dependencies})
target_link_libraries(ndt_scan_to_scan_node ${PCL_LIBRARIES})

# NDT OMP node (scan-to-map with ndt_omp)
add_executable(ndt_omp_node src/ndt_omp_node.cpp)
ament_target_dependencies(ndt_omp_node ${dependencies})
target_link_libraries(ndt_omp_node ${PCL_LIBRARIES})

# Install executables
install(TARGETS
  map_loader_node
  pose_relay_node
  localization_monitor
  ndt_scan_to_scan_node
  ndt_omp_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install Python scripts
install(PROGRAMS
  scripts/gt_publisher_node.py
  scripts/initial_pose_publisher.py
  scripts/build_map_from_gt.py
  scripts/ndt_evaluation_node.py
  scripts/ndt_evaluation_enhanced_node.py
  scripts/analyze_ndt_results.py
  scripts/odom_to_path_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install directories
install(DIRECTORY
  launch
  config
  rviz
  DESTINATION share/${PROJECT_NAME}
)

# Note: Maps are stored at workspace level, not in package

# Testing
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
