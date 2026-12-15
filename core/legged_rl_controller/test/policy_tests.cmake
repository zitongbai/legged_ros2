find_package(ament_cmake_gtest REQUIRED)
ament_add_gtest(test_policy
  test/test_math_parity.cpp
  test/test_policy_spec.cpp
  test/test_observation_history.cpp
  test/test_observation_assembler.cpp
  test/test_offline_trajectory.cpp
  test/test_policy_end_to_end.cpp)
target_compile_definitions(test_policy PRIVATE
  FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/"
  G1_POLICY="${CMAKE_CURRENT_SOURCE_DIR}/../../robots/g1_description/config/rl_policy/amp_policy/policy.yaml"
  G1_EVOLUTION_POLICY="${CMAKE_CURRENT_SOURCE_DIR}/../../robots/g1_description/config/rl_policy/evolution_policy/policy.yaml"
  GO2_POLICY="${CMAKE_CURRENT_SOURCE_DIR}/../../robots/go2_description/config/rl_policy/policy.yaml")
target_link_libraries(test_policy legged_rl_core)
ament_add_gtest(test_input_subscribers test/test_input_subscribers.cpp)
target_link_libraries(test_input_subscribers legged_rl_controller)
