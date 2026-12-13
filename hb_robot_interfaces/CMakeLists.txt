cmake_minimum_required(VERSION 3.8)
project(hb_robot_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CutFeaturePlan.msg"
  "msg/CutInterval.msg"
  "msg/KerfSegmentEvidence.msg"
  "msg/KerfEvidence.msg"
  "msg/KerfLaserSample.msg"
  "msg/KerfLaserBin.msg"
  "msg/KerfLaserProfile.msg"
  "msg/KerfRaySample.msg"
  "msg/WorkpieceReference.msg"
  "msg/TaskSessionStatus.msg"
  "action/RevalidateWorkpiece.action"
  "action/Escape.action"
  "msg/CutTraj.msg"
  "msg/CutAxisTrajectory.msg"
  "msg/KerfObservation.msg"
  "msg/KerfProcessSample.msg"
  "msg/KerfProcessHistory.msg"
  "msg/KerfIdentificationBin.msg"
  "msg/KerfIdentification.msg"
  "msg/CutInspectionSeeds.msg"
  "msg/TorchStatus.msg"
  "msg/TaskState.msg"
  "msg/ProfileEstimate.msg"
  "msg/ProfileCandidateEvaluation.msg"
  "msg/ProfileCandidateEvaluations.msg"
  "msg/PlatformImuMetrics.msg"
  "msg/PlatformSupervision.msg"
  "msg/KerfDepthProfile.msg"
  "msg/SchedulingDiagnostics.msg"
  "msg/CutLocalContext.msg"
  "msg/InspectionLaserRoute.msg"
  "srv/EvaluateKerf.srv"
  "srv/GetCutDefinition.srv"
  "srv/ReplayKerf.srv"
  "srv/Jog.srv"
  "srv/GenerateExplorePath.srv"
  "srv/ClearTorchFault.srv"
  "srv/CommitWorkpiece.srv"
  "srv/GenerateCutPath.srv"
  "srv/ApproveMotion.srv"
  "srv/CaptureCutEnvironment.srv"
  "action/ExecuteCut.action"
  "action/InspectCut.action"
  "action/InspectProfile.action"
  "action/RecoverCut.action"
  "action/InspectScene.action"
  "action/ReturnToInspectionHome.action"
  "action/CutProfile.action"
  "action/RelocalizeCut.action"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs sensor_msgs moveit_msgs
)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_include_directories(include)
ament_export_dependencies(rosidl_default_runtime rclcpp)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  add_executable(cut_interval_description_test test/cut_interval_description_test.cpp)
  target_include_directories(cut_interval_description_test PRIVATE include)
  target_compile_features(cut_interval_description_test PRIVATE cxx_std_17)
  add_test(NAME cut_interval_description_test COMMAND cut_interval_description_test)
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
