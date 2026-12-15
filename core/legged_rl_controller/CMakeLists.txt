cmake_minimum_required(VERSION 3.16)
project(legged_rl_controller)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(ament_cmake REQUIRED)
set(deps ament_index_cpp rclcpp std_srvs pluginlib hardware_interface controller_interface
  rclcpp_lifecycle legged_ros2_control realtime_tools sensor_msgs std_msgs geometry_msgs nav_msgs legged_ros2_controller legged_msgs)
foreach(dep IN LISTS deps)
  find_package(${dep} REQUIRED)
endforeach()

find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
if(NOT ONNXRUNTIME_ROOT)
  set(ONNXRUNTIME_ROOT "$ENV{ONNXRUNTIME_ROOT}")
endif()
if(NOT ONNXRUNTIME_ROOT)
  set(ONNXRUNTIME_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/onnxruntime")
endif()
find_path(ORT_INCLUDE onnxruntime_cxx_api.h HINTS "${ONNXRUNTIME_ROOT}/include" REQUIRED)
find_library(ORT_LIB onnxruntime HINTS "${ONNXRUNTIME_ROOT}/lib" REQUIRED)
get_filename_component(ORT_LIB_DIR "${ORT_LIB}" DIRECTORY)

add_library(legged_rl_core SHARED
  src/core/math_utils.cpp
  src/core/policy_spec.cpp
  src/core/observation_history.cpp
  src/core/observation_assembler.cpp
  src/core/onnx_policy_runner.cpp
  src/core/action_processor.cpp
  src/core/offline_trajectory.cpp
  src/core/policy.cpp)
target_include_directories(legged_rl_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>" "$<INSTALL_INTERFACE:include>")
target_include_directories(legged_rl_core PRIVATE "${ORT_INCLUDE}")
target_link_libraries(legged_rl_core PUBLIC Eigen3::Eigen PRIVATE yaml-cpp "${ORT_LIB}")
set_target_properties(legged_rl_core PROPERTIES INSTALL_RPATH "${ORT_LIB_DIR}")

add_library(legged_rl_controller SHARED src/ros/legged_rl_controller.cpp src/ros/input_subscribers.cpp)
target_link_libraries(legged_rl_controller PUBLIC legged_rl_core)
ament_target_dependencies(legged_rl_controller PUBLIC ${deps})
pluginlib_export_plugin_description_file(controller_interface legged_rl_controller_plugins.xml)
install(TARGETS legged_rl_controller legged_rl_core LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
ament_export_libraries(legged_rl_core)
ament_export_dependencies(Eigen3)

if(BUILD_TESTING)
  include(test/policy_tests.cmake)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_cppcheck REQUIRED)
  # Run cppcheck once with its GoogleTest macro definitions.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cppcheck)
  ament_cppcheck(LIBRARIES googletest INCLUDE_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/include")
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()
ament_package()
