cmake_minimum_required(VERSION 3.8)
project(g1_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

# Keep the URDF package://g1_description/meshes URI and reuse the MJCF assets.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/mjcf/meshes/head_link.STL")
  set(urdf_meshes mjcf/meshes)
else()
  set(urdf_meshes meshes)
  if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/meshes/head_link.STL")
    message(WARNING "Missing G1 meshes. Run scripts/setup/mujoco_models.py and rebuild g1_description for RViz.")
  endif()
endif()

install(
  DIRECTORY config launch ${urdf_meshes} urdf mjcf rviz2
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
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
