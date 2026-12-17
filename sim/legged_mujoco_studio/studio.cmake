# Add our client to the pinned MuJoCo source build. Keep Filament out of colcon.
function(add_legged_studio)
  add_executable(legged_mujoco_studio
    "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/src/main.cpp"
    "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/src/panel.cpp"
    "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/src/window.cpp")
  target_compile_features(legged_mujoco_studio PRIVATE cxx_std_20)
  target_include_directories(legged_mujoco_studio PRIVATE
    "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/../legged_mujoco_sim/include"
    "${mujoco_SOURCE_DIR}" "${mujoco_SOURCE_DIR}/src")
  target_link_libraries(legged_mujoco_studio PRIVATE
    mujoco::platform mujoco::mujoco absl::flags_parse Xrandr X11)
  add_dependencies(legged_mujoco_studio mujoco_studio_assets)
  set_target_properties(legged_mujoco_studio PROPERTIES INSTALL_RPATH "$ORIGIN/../lib")
  install(TARGETS legged_mujoco_studio RUNTIME DESTINATION bin COMPONENT legged_studio)
  install(FILES "$<TARGET_FILE:mujoco>" DESTINATION lib COMPONENT legged_studio)
  install(DIRECTORY "${CMAKE_RUNTIME_OUTPUT_DIRECTORY}/assets" DESTINATION bin COMPONENT legged_studio)
endfunction()

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  cmake_language(DEFER CALL add_legged_studio)
endif()
