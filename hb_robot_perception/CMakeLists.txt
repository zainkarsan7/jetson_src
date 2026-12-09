cmake_minimum_required(VERSION 3.8)
project(hb_robot_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(message_filters REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters segmentation search kdtree features registration)
find_package(pcl_conversions REQUIRED)
find_package(azure_kinect_ros2_driver_codex REQUIRED)
find_package(CGAL REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core calib3d)
find_package(hb_robot_interfaces REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(urdf REQUIRED)
find_package(geometric_shapes REQUIRED)

include_directories(include)

add_library(hb_perception
  src/observation_buffer.cpp
  src/rgbd_acquisition.cpp
  src/cropped_rgbd_acquisition.cpp
  src/scene_model.cpp
  src/workpiece_extractor.cpp
  src/profile_matcher.cpp
  src/profile_multisection.cpp
  src/profile_clustering.cpp
  src/profile_search.cpp
  src/profile_library.cpp
  src/profile_observation_model.cpp
  src/imu_stability_monitor.cpp
  src/observation_registrar.cpp
  src/profile_mesh_builder.cpp
)

# Optimise only the profile fitting hot path, including Eigen expressions.
# Keep debug symbols, assertions and existing floating-point semantics.
option(HB_OPTIMIZE_PROFILE_FIT "Compile profile fitting with -O2 and debug symbols" ON)
if(HB_OPTIMIZE_PROFILE_FIT AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  set_source_files_properties(src/profile_matcher.cpp src/profile_multisection.cpp
    src/profile_search.cpp src/profile_clustering.cpp PROPERTIES COMPILE_OPTIONS "-O2;-g")
endif()

target_include_directories(hb_perception
  PUBLIC 
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
 
)
ament_target_dependencies(hb_perception
  rclcpp
  geometry_msgs
  sensor_msgs
  tf2_eigen
  tf2
  tf2_ros
  message_filters
  pcl_conversions
  cv_bridge
  visualization_msgs
  hb_robot_interfaces
  shape_msgs
  azure_kinect_ros2_driver_codex
)
target_link_libraries(hb_perception
${OpenCV_LIBRARIES}
Eigen3::Eigen
CGAL::CGAL
pcl_common
pcl_filters
pcl_segmentation
pcl_search
pcl_kdtree
pcl_features
pcl_registration
)  

add_executable(perception_node
src/perception_node.cpp
)

ament_target_dependencies(perception_node
  rclcpp
  sensor_msgs
  geometry_msgs
  visualization_msgs
  pcl_conversions
  tf2_ros
  hb_robot_interfaces
  tf2_eigen
  moveit_msgs
  moveit_ros_planning_interface
  
)
target_link_libraries(perception_node
hb_perception
)

add_executable(lidar_extrinsic_calibrator
src/lidar_extrinsic_calibrator.cpp
)

target_link_libraries(lidar_extrinsic_calibrator 
hb_perception
)
ament_target_dependencies(lidar_extrinsic_calibrator
  rclcpp
  sensor_msgs
  std_srvs
  visualization_msgs
  pcl_conversions
  tf2_ros
  hb_robot_interfaces
  tf2_eigen
  moveit_msgs
  moveit_ros_planning_interface
  
)

add_executable(collision_publisher_node
src/collision_publisher_node.cpp
)


ament_target_dependencies(collision_publisher_node
  rclcpp
  sensor_msgs
  cv_bridge
)
target_link_libraries(collision_publisher_node
hb_perception
)

add_executable(capture_cut_environment_node
src/capture_cut_environment.cpp)
ament_target_dependencies(capture_cut_environment_node
  rclcpp
  rcl_interfaces
  hb_robot_interfaces
  sensor_msgs
  geometry_msgs
  shape_msgs
  moveit_msgs
  std_srvs
  visualization_msgs
  tf2
  tf2_ros
  urdf
  geometric_shapes
)
target_link_libraries(capture_cut_environment_node
Eigen3::Eigen)


add_executable(platform_telemetry_node
src/platform_telemetry_node.cpp)
ament_target_dependencies(platform_telemetry_node
rclcpp
sensor_msgs
geometry_msgs
std_msgs
hb_robot_interfaces
)
target_link_libraries(platform_telemetry_node
hb_perception)


install(
  TARGETS 
  hb_perception
  EXPORT hb_perceptionTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS 
  perception_node
  collision_publisher_node
  platform_telemetry_node
  lidar_extrinsic_calibrator
  capture_cut_environment_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_export_targets(
  hb_perceptionTargets
  HAS_LIBRARY_TARGET
)


ament_export_dependencies(
  OpenCV
  rclcpp
  geometry_msgs
  sensor_msgs
  tf2_eigen
  tf2
  tf2_ros
  message_filters
  PCL
  pcl_conversions
  CGAL
  cv_bridge
  shape_msgs
  azure_kinect_ros2_driver_codex
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(profile_clustering_test test/profile_clustering_test.cpp TIMEOUT 300)
  target_link_libraries(profile_clustering_test hb_perception)
  add_executable(profile_clustering_replay test/profile_clustering_replay.cpp)
  target_link_libraries(profile_clustering_replay hb_perception)
  ament_add_gtest(profile_search_test test/profile_search_test.cpp TIMEOUT 180)
  target_link_libraries(profile_search_test hb_perception)
  add_executable(profile_search_benchmark test/profile_search_benchmark.cpp)
  target_link_libraries(profile_search_benchmark hb_perception)
  ament_add_gtest(profile_library_test test/profile_library_test.cpp TIMEOUT 300)
  target_link_libraries(profile_library_test hb_perception)
  ament_add_gtest(rgbd_projection_test test/rgbd_projection_test.cpp)
  target_link_libraries(rgbd_projection_test hb_perception)
  # Exhaustive reflected/quarter-turn search is intentionally slow on the Jetson.
  ament_add_gtest(profile_selection_test test/profile_selection_test.cpp TIMEOUT 600)
  target_link_libraries(profile_selection_test hb_perception)
  ament_add_gtest(profile_pose_test test/profile_pose_test.cpp)
  target_link_libraries(profile_pose_test hb_perception)
  ament_add_gtest(profile_registration_test test/profile_registration_test.cpp TIMEOUT 180)
  target_link_libraries(profile_registration_test hb_perception)
  add_executable(profile_fit_replay test/profile_fit_replay.cpp)
  target_link_libraries(profile_fit_replay hb_perception)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
