cmake_minimum_required(VERSION 3.16)
project(legged_msgs)
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HeightScan.msg"
  "msg/RLDiagnostics.msg"
  "msg/SimLowState.msg"
  "msg/SimLowCmd.msg"
  "msg/GoalStatus.msg"
  "msg/StudioInput.msg"
  "msg/StudioStatus.msg"
  DEPENDENCIES std_msgs builtin_interfaces sensor_msgs)
ament_export_dependencies(rosidl_default_runtime)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()
ament_package()
