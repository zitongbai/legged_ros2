# legged_ros2 Developer & Agent Guidelines

This file applies to the entire `legged_ros2` repository—a ROS 2 Humble, `ros2_control`, and ONNX Runtime framework for synchronous RL policy deployment on legged robots.

## Working Directories

- **Git repository root**: `<workspace_root>/src/legged_ros2` (inspect source, edit files, run Git commands here).
- **ROS 2 workspace root**: `<workspace_root>` (e.g., `~/deploy_ws`). **Run all `colcon` commands from here** (`colcon build`, `colcon test`, `colcon list`, `colcon test-result`) so `build/`, `install/`, and `log/` stay in the workspace root.
- **Training reference (read-only)**: external training repos (e.g., `terrain_lab`) are strictly read-only for verifying training-side observation math, constants, and data contracts.

## Package Layout & Ownership

| Path | Responsibility |
| --- | --- |
| `core/legged_msgs` | `HeightScan` and `RLDiagnostics` message definitions |
| `core/legged_ros2_control` | Vendor-agnostic `LeggedSystemInterface`, canonical `/joy` mapping |
| `core/legged_ros2_controller` | `LeggedController` base class, zero-allocation `JointInterface`, and `StaticController` |
| `core/legged_rl_controller` | Pure C++ `legged_rl_core` library, thin `LeggedRLController` ROS 2 plugin, and `gtest` suite |
| `hardware/legged_unitree_hardware` | Unitree Go2/G1 `SystemInterface` plugins, CRC, Joy bridges, `unitree_lidar` service management and shared `bringup.launch.py` |
| `perception/legged_mapping` | FAST-LIO input configuration and ground-aligned odometry bridge + tests |
| `perception/legged_elevation` | GPU elevation mapping and height-scan integration |
| `robots/{go2,g1,legged}_description` | URDF/Xacro, launch files, controller/teleop YAML, and RL policy bundles |
| `tools/legged_teleop` | Keyboard, joystick and velocity-to-goal adapter |
| `third_party/` | Untracked local dependencies (`README.md` and `COLCON_IGNORE` are tracked in Git) |

### Architectural Boundaries

**Shared packages provide capabilities. Robot description packages own configuration and launch entry points.**

- Keep shared code and reusable launch files free of robot-specific names and branches.
- Store robot-specific parameters in `<robot>_description/config/`. Compose shared launches and pass parameters from user-facing entry points in `<robot>_description/launch/`.
- **Acceptance criterion** — A new robot can reuse existing capabilities without changes to shared code or launch files.

- Robot descriptions own sensor profiles and driver launch files. Keep localization and calibration as consumers. Never switch robot services from a launch file.
- Keep `core/` **100% vendor-agnostic** (zero Unitree/Booster SDK headers or dependencies).
- Keep vendor SDKs and message dependencies isolated in `hardware/` and `third_party/`.
- Always use the standard `controller_manager/ros2_control_node`; do not reintroduce custom control runtime wrappers.

## Build & Test

`third_party/COLCON_IGNORE` is tracked in Git so plain `colcon build` only builds this repository's packages. Third-party dependencies are installed/built via dedicated scripts in `scripts/setup/`. Keep `deps.repos` and `unitree_sim.repos` at the repository root. Each setup script imports only its own dependencies. Simulation launch and environment scripts live in `scripts/sim/`.

Keep cross-package integration tests in `test/`. Run package-local tests with `colcon test`, including the mocked Unitree lidar service tests in `hardware/legged_unitree_hardware/test/`. Verify the installed CLI offline with `ros2 run legged_unitree_hardware unitree_lidar --help`.

### First-Time Dependency Setup (from `<workspace_root>`)

```bash
# ONNX Runtime (auto-detects x86_64/aarch64; supports --tarball for offline use)
src/legged_ros2/scripts/setup/onnxruntime.sh

# Pinned Unitree ROS 2 message packages (unitree_api, unitree_go, unitree_hg)
src/legged_ros2/scripts/setup/unitree_msgs.sh

# Optional: Unitree MuJoCo Sim2Sim (MuJoCo 3.3.6 + unitree_sdk2 + unitree_mujoco)
src/legged_ros2/scripts/setup/unitree_sim.sh

# Optional: Perception stack (Livox-SDK2, livox_ros_driver2, FAST_LIO)
src/legged_ros2/scripts/setup/perception.sh

# Optional GPU elevation venv and smoke test
src/legged_ros2/scripts/setup/elevation_venv.sh
```

### Standard Build & Test (from `<workspace_root>`)

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

```bash
source /opt/ros/humble/setup.bash
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 colcon test --return-code-on-test-failure
colcon test-result --verbose
source install/local_setup.bash
python3 -m pytest -q src/legged_ros2/test src/legged_ros2/tools/legged_calibration/test
```

- For fast iteration on RL code, use `--packages-up-to legged_rl_controller` for build and `--packages-select legged_rl_controller` for test.
- After modifying shared messages, hardware interfaces, pluginlib exports, or cross-package configs, run a full workspace build and test.
- Always check error, failure, and skipped counts in `colcon test-result --verbose`, and clearly distinguish unit tests, read-only bringup, Sim2Sim, and real-robot tests when reporting verification.

## Control, Real-Time & Policy Invariants

- **`legged_rl_core` purity**: keep zero ROS 2 / DDS / `ros2_control` dependencies in `include/legged_rl_controller/core/` and `src/core/`. Expose `Policy::configure / reset / step` as the single pure C++ entry point; keep ROS subscriptions, lifecycle, and diagnostics in `src/ros/`.
- **Thin controller loop**: keep `LeggedRLController::update()` to four core steps—read robot state, collect external input snapshot, run `policy_->step()`, write joint commands—plus non-blocking `RealtimePublisher` diagnostics.
- **RT path discipline**: pre-allocate all buffers in `on_configure()`. Never call `spin_some()`, `std::cout`, blocking locks, or unnecessary heap allocations inside `read()`, `update()`, or `write()`.
- **Safe deactivation**: in `on_deactivate()`, always write a safe damping command **before** calling `LeggedController::on_deactivate()` to release loaned interfaces.
- **Single source of truth & fail-fast**: The `robot.joint_names` field in the `policy.yaml` selected by `policy_config_path` is the sole authority for policy joint order; map hardware and offline trajectory joints by name. Fail fast on any schema, port, shape, rate (`update_rate` vs `1/dt`), or semantic mismatch—never silently zero-fill or guess.
- **Observation & perception semantics**:
  - `HeightScan.msg` carries raw `z_sensor - z_ground` in `header.frame_id`; the policy subtracts `height_offset` exactly once.
  - Keep quaternion convention (`xyzw` vs Eigen `wxyz`), `yaw_quat` (`atan2`), the two distinct 6D rotation encodings (`yaw_free_rot_tan_norm` vs `rot6d_first_two_cols`), history layout (`term_major` / `frame_major`), perception gate consumption tracking, and action scaling aligned with `terrain_lab` and locked by unit tests.
- **Safety latching**: stale `cmd_vel` zeros velocity commands; invalid robot state, missing/stale required perception/odom/anchor inputs, inference exceptions, or NaN/Inf outputs/hidden states must latch safe damping until `on_deactivate()` + `on_activate()`.

## Safe Verification (Read-Only & Unitree Sim2Sim)

Broadcast-only bringup is strictly read-only. Static and RL bringup default to `enable_lowlevel_write:=false` with broadcasters active and motion controllers inactive.

**Read-only bringup (isolated ROS domain, no robot output):**
```bash
cd <workspace_root>
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=182
ros2 launch go2_description bringup_rl.launch.py enable_lowlevel_write:=false
```

**Unitree MuJoCo Sim2Sim (G1 29-DOF):**
```bash
# Terminal 1
src/legged_ros2/scripts/sim/run_unitree.sh g1 --elastic-band

# Terminal 2
source src/legged_ros2/scripts/sim/env_unitree.sh
ros2 launch g1_description bringup_rl.launch.py enable_lowlevel_write:=true
```

## Coding Style & Delivery

- **Formatting & naming**: C++17 with 2-space indentation; Python with 4-space indentation. Use `CamelCase` for types/classes and `snake_case` for functions, variables, and filenames. Place public headers in `include/`, sources in `src/`, and tests in `test/`.
- **Plugin consistency**: whenever adding or renaming a plugin, keep `CMakeLists.txt`, `package.xml`, pluginlib XML, Xacro, and controller YAML in sync and run package lints/tests.
- **Documentation sync**: update `README.md`, `third_party/README.md`, or relevant files under `docs/` whenever interfaces, configs, or launch workflows change.
- **Commits**: use short, imperative single-line subjects; include behavior changes and exact validation commands in PR descriptions.
