cmake_minimum_required(VERSION 3.8)
project(hb_robot_skills)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(OpenCV REQUIRED COMPONENTS core)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(hb_robot_interfaces REQUIRED)
find_package(hb_robot_baumer REQUIRED)
find_package(hb_robot_perception REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(ompl REQUIRED)
find_package(ur_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(azure_kinect_ros2_driver_codex REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
include_directories(include)

add_library(hb_motion
  src/motion/ompl_simplification.cpp
  src/motion/transit_planner.cpp
  src/motion/cut_graph_planner.cpp
  src/motion/cut_candidate_graph.cpp
  src/motion/cut_process_trajectory_generator.cpp
  src/motion/exploration_planner.cpp
  src/motion/trajectory_validator.cpp
  src/motion/cut_planner.cpp
)

target_include_directories(hb_motion
PUBLIC 
  ${OMPL_INCLUDE_DIRS}
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(hb_motion
  rclcpp
  geometry_msgs
  moveit_ros_planning_interface
  moveit_msgs
  hb_robot_interfaces
  tf2_eigen
  

)
target_link_libraries(hb_motion

hb_robot_perception::hb_perception
${OMPL_LIBRARIES}
)

add_executable(cut_planning_debugger
  src/cut_planning_debugger.cpp src/cut_relocalizer.cpp src/cut_laser_station.cpp)
target_compile_features(cut_planning_debugger PRIVATE cxx_std_17)
ament_target_dependencies(cut_planning_debugger rclcpp std_srvs hb_robot_interfaces hb_robot_baumer
  geometry_msgs sensor_msgs std_msgs visualization_msgs moveit_msgs moveit_core
  moveit_ros_planning moveit_ros_planning_interface tf2_eigen)
target_link_libraries(cut_planning_debugger hb_motion hb_robot_perception::hb_perception)
install(TARGETS cut_planning_debugger RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/planning_debug_snapshot.py scripts/planning_debug_rviz.py DESTINATION lib/${PROJECT_NAME})

add_executable(cut_debug_node src/cut_debug_node.cpp)
ament_target_dependencies(cut_debug_node
  rclcpp
  geometry_msgs
  hb_robot_interfaces
  Eigen3
  tf2_eigen
  moveit_msgs
  moveit_ros_planning_interface
  ur_msgs
)

add_executable(cut_debug_node_torch src/cut_debug_node_torch.cpp)
ament_target_dependencies(cut_debug_node_torch
  rclcpp
  geometry_msgs
  hb_robot_interfaces
  Eigen3
  tf2_eigen
  moveit_msgs
  moveit_ros_planning_interface
  ur_msgs
  hb_robot_interfaces
)
target_link_libraries(cut_debug_node_torch
hb_motion
)

add_executable(cut_height_debug_node src/cut_height_debug_node.cpp)
ament_target_dependencies(cut_height_debug_node
  rclcpp
  geometry_msgs
  hb_robot_interfaces
  Eigen3
  tf2_eigen
  moveit_msgs
  moveit_ros_planning_interface
  ur_msgs
  hb_robot_interfaces
)
target_link_libraries(cut_height_debug_node
hb_motion
)


add_executable(approve_motion_server
src/approve_motion_server.cpp)

ament_target_dependencies(approve_motion_server
rclcpp
hb_robot_interfaces
)

add_executable(return_to_inspection_home_server src/return_to_inspection_home_server.cpp)
ament_target_dependencies(return_to_inspection_home_server rclcpp rclcpp_action hb_robot_interfaces
  moveit_ros_planning moveit_ros_planning_interface)
target_link_libraries(return_to_inspection_home_server hb_motion)

add_executable(inspect_scene_server
src/inspect_scene_server.cpp)

ament_target_dependencies(inspect_scene_server 
  rclcpp
  rclcpp_action
  geometry_msgs
  hb_robot_interfaces
  Eigen3
  tf2_eigen
  sensor_msgs
  moveit_msgs
  moveit_ros_planning_interface
  visualization_msgs
)

target_link_libraries(inspect_scene_server
hb_motion
hb_robot_perception::hb_perception
)

add_executable(rgbd_subscriber_debug_node src/rgbd_subscriber_debug_node.cpp)
ament_target_dependencies(rgbd_subscriber_debug_node
  rclcpp
  azure_kinect_ros2_driver_codex
)

add_executable(inspect_profile_server
src/inspect_profile_server.cpp)

ament_target_dependencies(inspect_profile_server 
  rclcpp
  rclcpp_action
  geometry_msgs
  hb_robot_interfaces
  Eigen3
  tf2_eigen
  sensor_msgs
  moveit_msgs
  moveit_ros_planning
  moveit_core
  shape_msgs
  moveit_ros_planning_interface
  visualization_msgs
)

target_link_libraries(inspect_profile_server
hb_motion
hb_robot_perception::hb_perception
)

add_library(kerf_inprocess src/kerf_inprocess.cpp)
ament_target_dependencies(kerf_inprocess rclcpp hb_robot_interfaces ament_index_cpp)
target_include_directories(kerf_inprocess PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(kerf_inprocess Python3::Python opencv_core)
add_executable(inspect_cut_server src/inspect_cut_server.cpp)
ament_target_dependencies(inspect_cut_server
  rclcpp rclcpp_action geometry_msgs hb_robot_interfaces hb_robot_baumer Eigen3 tf2_eigen
  sensor_msgs std_msgs visualization_msgs moveit_msgs moveit_ros_planning_interface moveit_ros_planning moveit_core)
target_link_libraries(inspect_cut_server kerf_inprocess hb_motion hb_robot_perception::hb_perception)

add_executable(task_state_server src/task_state_server.cpp)
ament_target_dependencies(task_state_server 
rclcpp hb_robot_interfaces moveit_msgs std_msgs std_srvs
moveit_ros_planning_interface
moveit_ros_planning
)
target_link_libraries(task_state_server hb_robot_perception::hb_perception)
add_executable(revalidate_workpiece_server src/revalidate_workpiece_server.cpp)
ament_target_dependencies(revalidate_workpiece_server rclcpp rclcpp_action hb_robot_interfaces
  moveit_ros_planning_interface tf2_eigen)
target_link_libraries(revalidate_workpiece_server hb_robot_perception::hb_perception)

add_executable(cut_profile_server
src/cut_profile_server.cpp src/cut_recovery.cpp)
target_sources(cut_profile_server PRIVATE src/cut_relocalizer.cpp src/cut_laser_station.cpp src/relocalize_cut_action.cpp src/recut_reuse.cpp src/flange_lead_in.cpp)
ament_target_dependencies(cut_profile_server moveit_ros_planning)

ament_target_dependencies(cut_profile_server
  std_srvs
  rclcpp
  rclcpp_action
  geometry_msgs
  hb_robot_interfaces
  Eigen3
  tf2_eigen
  sensor_msgs
  moveit_msgs
  moveit_ros_planning_interface
  visualization_msgs
  ur_msgs
  hb_robot_baumer
)

target_link_libraries(cut_profile_server
hb_motion
hb_robot_perception::hb_perception
)


install(
  TARGETS
    task_state_server
    revalidate_workpiece_server
    return_to_inspection_home_server
    inspect_scene_server
    inspect_profile_server
    inspect_cut_server
    kerf_inprocess
    approve_motion_server
    cut_profile_server
    hb_motion
    cut_debug_node
    cut_debug_node_torch
    cut_height_debug_node
    rgbd_subscriber_debug_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(PROGRAMS scripts/capture_cut_environment scripts/plot_kerf_depth.py scripts/kerf_identification_node.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/kerf_inprocess.py scripts/kerf_opencv_runtime.py scripts/kerf_identification_engine.py scripts/kerf_operational_support.py scripts/kerf_surface_support.py scripts/kerf_depth_locator.py scripts/kerf_retrospective_evidence.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config docs DESTINATION share/${PROJECT_NAME})
install(FILES scripts/cut_environment_filter.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(planning_debug_fixture_test test/planning_debug_fixture_test.cpp)
  ament_target_dependencies(planning_debug_fixture_test rclcpp sensor_msgs std_msgs)
  ament_add_gtest(profile_capture_lifecycle_test test/profile_capture_lifecycle_test.cpp)
  ament_target_dependencies(profile_capture_lifecycle_test rclcpp tf2_ros sensor_msgs)
  target_link_libraries(profile_capture_lifecycle_test hb_robot_perception::hb_perception)
  set_tests_properties(profile_capture_lifecycle_test PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=218" TIMEOUT 30)
  ament_add_gtest(inspection_home_test test/inspection_home_test.cpp)
  ament_target_dependencies(inspection_home_test moveit_core rclcpp)
  ament_add_gtest(profile_scene_update_test test/profile_scene_update_test.cpp)
  ament_add_gtest(profile_planning_client_test test/profile_planning_client_test.cpp)
  ament_target_dependencies(profile_planning_client_test rclcpp hb_robot_interfaces moveit_msgs)
  set_tests_properties(profile_planning_client_test PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=218" TIMEOUT 90)
  ament_target_dependencies(profile_scene_update_test rclcpp hb_robot_interfaces moveit_msgs Eigen3)
  set_tests_properties(profile_scene_update_test PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=217" TIMEOUT 60)
  ament_add_gtest(flange_lead_in_test test/flange_lead_in_test.cpp)
  ament_add_gtest(flange_entry_io_test test/flange_entry_io_test.cpp)
  ament_add_pytest_test(flange_phase_sequence_test test/test_flange_phase_sequence.py TIMEOUT 30)
  ament_target_dependencies(flange_entry_io_test rclcpp ur_msgs hb_robot_interfaces)
  set_tests_properties(flange_entry_io_test PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=219" TIMEOUT 30)
  ament_target_dependencies(flange_lead_in_test moveit_core moveit_msgs moveit_ros_planning_interface hb_robot_perception)
  target_link_libraries(flange_lead_in_test hb_motion)
  ament_add_gtest(ompl_simplification_test test/ompl_simplification_test.cpp)
  ament_target_dependencies(ompl_simplification_test moveit_core moveit_msgs moveit_ros_planning_interface)
  target_link_libraries(ompl_simplification_test hb_motion)
  ament_add_gtest(residual_trajectory_test test/residual_trajectory_test.cpp)
  ament_target_dependencies(residual_trajectory_test moveit_core moveit_msgs moveit_ros_planning_interface)
  ament_add_gtest(kerf_inprocess_test test/kerf_inprocess_test.cpp)
  target_link_libraries(kerf_inprocess_test kerf_inprocess)
  ament_target_dependencies(kerf_inprocess_test rclcpp hb_robot_interfaces sensor_msgs)
  target_compile_definitions(kerf_inprocess_test PRIVATE KERF_TEST_SOURCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}")
  set_tests_properties(kerf_inprocess_test PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=217;OPENBLAS_NUM_THREADS=1;OMP_NUM_THREADS=1" TIMEOUT 60)
  ament_add_pytest_test(kerf_inprocess_python_test test/test_kerf_inprocess.py)
  ament_add_pytest_test(kerf_opencv_runtime_test test/test_kerf_opencv_runtime.py)
  ament_add_gtest(torch_io_channel_test test/torch_io_channel_test.cpp)
  ament_add_gtest(isolated_service_executor_test test/isolated_service_executor_test.cpp)
  ament_target_dependencies(isolated_service_executor_test rclcpp std_srvs hb_robot_interfaces)
  set_tests_properties(isolated_service_executor_test PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=217" TIMEOUT 15)
  ament_add_gtest(kerf_support_join_test test/kerf_support_join_test.cpp test/kerf_extremity_policy_test.cpp test/kerf_reentry_join_test.cpp test/kerf_gap_led_test.cpp)
  ament_target_dependencies(kerf_support_join_test hb_robot_interfaces rclcpp)
  ament_add_gtest(inspection_action_result_test test/inspection_action_result_test.cpp)
  ament_target_dependencies(inspection_action_result_test rclcpp rclcpp_action hb_robot_interfaces sensor_msgs)
  set_tests_properties(inspection_action_result_test PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=217" TIMEOUT 40)
  ament_target_dependencies(torch_io_channel_test rclcpp ur_msgs hb_robot_interfaces)
  set_tests_properties(torch_io_channel_test PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=217" TIMEOUT 30)
  ament_add_gtest(flap_command_wait_test test/flap_command_wait_test.cpp)
  ament_target_dependencies(flap_command_wait_test rclcpp std_srvs)
  set_tests_properties(flap_command_wait_test PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=217" TIMEOUT 30)
  ament_add_gtest(checked_joint_path_test test/checked_joint_path_test.cpp)
  ament_add_gtest(scene_refresh_retry_test test/scene_refresh_retry_test.cpp)
  ament_target_dependencies(checked_joint_path_test moveit_core moveit_msgs moveit_ros_planning)
  ament_add_gtest(guided_transit_bridge_test test/guided_transit_bridge_test.cpp)
  ament_target_dependencies(guided_transit_bridge_test moveit_core moveit_msgs moveit_ros_planning_interface)
  ament_add_gtest(stored_route_endpoints_test test/stored_route_endpoints_test.cpp)
  ament_target_dependencies(stored_route_endpoints_test moveit_core moveit_msgs rclcpp)
  ament_add_gtest(kerf_axis_trajectory_test test/kerf_axis_trajectory_test.cpp)
  ament_target_dependencies(kerf_axis_trajectory_test moveit_core moveit_msgs moveit_ros_planning_interface hb_robot_interfaces tf2_eigen)
  target_link_libraries(kerf_axis_trajectory_test hb_motion hb_robot_perception::hb_perception)
  ament_add_gtest(torch_axis_geometry_test test/torch_axis_geometry_test.cpp)
  target_link_libraries(torch_axis_geometry_test Eigen3::Eigen)
  ament_add_gtest(cut_graph_planner_test test/cut_graph_planner_test.cpp)
  ament_target_dependencies(cut_graph_planner_test moveit_core moveit_msgs moveit_ros_planning_interface)
  target_link_libraries(cut_graph_planner_test hb_motion hb_robot_perception::hb_perception)
  ament_add_pytest_test(kerf_surface_support_test test/test_kerf_surface_support.py)
  ament_add_pytest_test(kerf_depth_locator_test test/test_kerf_depth_locator.py)
  ament_add_pytest_test(kerf_reentry_join_test test/test_kerf_reentry_join.py)
  ament_add_pytest_test(kerf_retrospective_evidence_test test/test_kerf_retrospective_evidence.py)
  ament_add_pytest_test(kerf_operational_support_test test/test_kerf_operational_support.py)
  ament_add_pytest_test(kerf_voltage_activity_test test/test_kerf_voltage_activity.py)
  ament_add_pytest_test(kerf_extremity_policy_test test/test_kerf_extremity_policy.py)
  ament_add_pytest_test(kerf_gap_led_test test/test_kerf_gap_led.py)
  ament_add_pytest_test(kerf_laser_consensus_test test/test_kerf_laser_consensus.py)
  ament_add_pytest_test(kerf_endpoint_exclusion_test test/test_kerf_endpoint_exclusion.py)
  ament_add_pytest_test(kerf_flange_edge_test test/test_kerf_flange_edge.py)
  ament_add_pytest_test(kerf_delivery_test test/test_kerf_delivery.py)
  ament_add_pytest_test(kerf_multimodal_test test/test_kerf_multimodal.py)
  ament_add_gtest(kerf_process_recorder_test test/kerf_process_recorder_test.cpp)
  ament_target_dependencies(kerf_process_recorder_test hb_robot_interfaces)
  ament_add_gtest(inspection_station_view_test test/inspection_station_view_test.cpp)
  target_link_libraries(inspection_station_view_test Eigen3::Eigen)
  ament_add_gtest(local_model_registration_test test/local_model_registration_test.cpp)
  target_link_libraries(local_model_registration_test Eigen3::Eigen)
  ament_add_gtest(local_correction_mode_test test/local_correction_mode_test.cpp)
  target_link_libraries(local_correction_mode_test Eigen3::Eigen)
  ament_add_gtest(profile_view_policy_test test/profile_view_policy_test.cpp)
  ament_target_dependencies(profile_view_policy_test moveit_core moveit_msgs)
  ament_add_gtest(inspect_cut_runtime_test test/inspect_cut_runtime_test.cpp)
  ament_target_dependencies(inspect_cut_runtime_test rclcpp std_msgs hb_robot_interfaces)
  set_tests_properties(inspect_cut_runtime_test PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1")
  ament_add_gtest(local_cut_registration_test test/local_cut_registration_test.cpp)
  ament_target_dependencies(local_cut_registration_test hb_robot_interfaces tf2_eigen moveit_ros_planning moveit_core)
  ament_add_gtest(kerf_depth_profile_test test/kerf_depth_profile_test.cpp)
  ament_add_gtest(laser_line_inspection_test test/laser_line_inspection_test.cpp)
  ament_target_dependencies(laser_line_inspection_test hb_robot_interfaces hb_robot_baumer tf2_eigen
    sensor_msgs rclcpp visualization_msgs moveit_ros_planning_interface moveit_ros_planning moveit_core)
  target_link_libraries(laser_line_inspection_test hb_motion hb_robot_perception::hb_perception)
  ament_add_gtest(inspection_laser_route_test test/inspection_laser_route_test.cpp)
  ament_target_dependencies(inspection_laser_route_test hb_robot_interfaces hb_robot_baumer tf2_eigen
    sensor_msgs rclcpp visualization_msgs moveit_ros_planning_interface moveit_ros_planning moveit_core)
  target_link_libraries(inspection_laser_route_test hb_motion hb_robot_perception::hb_perception)
  ament_target_dependencies(kerf_depth_profile_test hb_robot_interfaces tf2_eigen sensor_msgs rclcpp visualization_msgs)
  target_link_libraries(kerf_depth_profile_test hb_robot_perception::hb_perception)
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
