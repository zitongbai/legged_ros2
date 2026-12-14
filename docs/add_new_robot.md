# Adding a robot

1. Add a description package under `robots/` with Xacro, configuration, meshes and launch entry points. Install these assets into its ROS share directory.
2. Create a plugin package under `hardware/` deriving from `legged::LeggedSystemInterface`. Keep protocol definitions, motor indices and checksums there. Export it through pluginlib as `hardware_interface::SystemInterface`. Unitree variants can share the Unitree topic adapter.
3. Declare position, velocity, effort, kp and kd commands per joint. Include finite effort limits, position, velocity, effort, position_des and velocity_des state interfaces, and a named IMU. Check that the driver maps every joint exactly once.
4. Use the official controller manager. Configure the broadcasters and static controller first. Start with low-level writes disabled. A vendor joystick bridge may publish the [standard Joy layout](../core/legged_ros2_control/include/legged_ros2_control/joy_mapping.hpp).
5. Add the [policy bundle](rl_customization.md). Verify the IMU frame, units, joint names and training order. Test stale inputs, transitions and fault recovery before enabling any outputs.

The [architecture guide](architecture.md) describes ownership, timing and launch modes.
