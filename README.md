# legged_ros2

[![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04-blue.svg?logo=ubuntu)](https://ubuntu.com/)
[![ROS 2 Humble](https://img.shields.io/badge/ROS2-Humble-blue.svg?logo=ros)](https://docs.ros.org/en/humble/index.html)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-blue.svg)](https://isocpp.org/)

Modular ROS 2 Humble framework for synchronous ONNX RL policy deployment on legged robots, built on standard `ros2_control`.

- **Standard `ros2_control` runtime**: runs directly on `controller_manager/ros2_control_node` with vendor-decoupled hardware plugins and standard `sensor_msgs/msg/Joy` teleop.
- **Pure C++ RL core**: `legged_rl_core` has zero ROS 2 dependencies (`Policy::configure / reset / step`) and supports multi-input ONNX policies (1D proprioception with per-term history, 4D `HeightScan`, GRU/LSTM hidden states, perception gate, and offline reference trajectories) via a single `policy.yaml` contract.
- **Ready-to-run robots**: includes Unitree Go2 and 29-DOF G1 descriptions, trained policies, and self-contained Unitree MuJoCo Sim2Sim scripts. Broadcast-only bringup is always read-only. Static and RL bringup default to read-only (`enable_lowlevel_write:=false`).

> [中文文档 (Chinese Documentation)](docs/zh/index.md)

---

## Repository Structure

| Path | Responsibility |
| --- | --- |
| `core/legged_msgs` | Custom interface messages (`HeightScan.msg`, `RLDiagnostics.msg`, `SimLowState.msg`, `SimLowCmd.msg`) |
| `core/legged_ros2_control` | Vendor-agnostic `LeggedSystemInterface` base class, `joy_mapping` |
| `core/legged_ros2_controller` | `LeggedController` base class, zero-allocation `JointInterface`, and `StaticController` (stand on both robots, sit on Go2) |
| `core/legged_rl_controller` | Pure C++ `legged_rl_core` engine + thin `LeggedRLController` ROS 2 plugin + `gtest` suite |
| `hardware/legged_sim_hardware` | Named joint and IMU transport between ros2_control and simulation |
| `sim/legged_mujoco_sim` | [MuJoCo 4.1.0 terrain and LiDAR simulation for G1 and Go2](docs/mujoco4.md) |
| `hardware/legged_unitree_hardware` | Unitree Go2/G1 `SystemInterface` plugins, CRC, Joy bridges, `unitree_lidar` service management and shared `bringup.launch.py` |
| `perception/legged_mapping` | FAST-LIO input configuration and ground-aligned odometry bridge |
| `perception/legged_elevation` | GPU elevation mapping and height-scan integration |
| `robots/{go2,g1,legged}_description` | URDF/Xacro, launch entry points, controller/teleop YAML, and RL policy bundles |
| `tools/legged_teleop` | Keyboard, joystick and velocity-to-goal adapter |
| `tools/unitree_mjcf/` | Regenerate G1 Rev 1.0 and Go2 MJCF from local Xacro and policy defaults |
| `scripts/setup/` | Install individual dependencies and build the optional perception and simulation stacks |
| `scripts/sim/` | Run Unitree MuJoCo and load the simulation environment in Bash or Zsh |
| `test/` | Cross-package launch and Livox SDK integration tests |
| `third_party/` | Local untracked vendor checkouts & runtimes (`COLCON_IGNORE` tracked; managed via `deps.repos`, `unitree_sim.repos`, and `scripts/`) |

---

## Quick Start (Self-Contained Build & Test)

Run all commands from your ROS 2 workspace root (e.g., `~/deploy_ws`) after installing the [prerequisites](docs/installation.md):

```bash
# 1. Install ONNX Runtime into third_party/onnxruntime/ (auto-detects x86_64 / aarch64)
src/legged_ros2/scripts/setup/onnxruntime.sh

# 2. Fetch and build pinned Unitree ROS 2 message packages into workspace install/
src/legged_ros2/scripts/setup/unitree_msgs.sh

# 3. Prepare MuJoCo 4 and the robot meshes
src/legged_ros2/scripts/setup/mujoco4.sh
src/legged_ros2/scripts/setup/mujoco_models.py

# 4. Build this repository's packages
source /opt/ros/humble/setup.bash
colcon build --symlink-install

# 5. Run unit tests and linters
source install/local_setup.bash
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 colcon test --return-code-on-test-failure
colcon test-result --verbose
python3 -m pytest -q src/legged_ros2/test src/legged_ros2/tools/legged_calibration/test
```

For a hardware-only build, skip `mujoco4.sh` and append `--cmake-args -DBUILD_MUJOCO_SIM=OFF` to the build command. Run `mujoco_models.py` before building to include the G1 meshes in RViz.
For offline installation or custom ONNX Runtime paths, see [third_party/README.md](third_party/README.md).

---

## Common Workflows

### MuJoCo 4 with ros2_control

Studio opens by default. Follow the [native build instructions](docs/mujoco4.md#安装图形界面), or pass `headless:=true` to run without Studio. Start one robot in a dedicated localhost domain. The initial pose stays held until you [activate the controllers and release the hold](docs/mujoco4.md#启动与控制).

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=193
ros2 launch g1_description bringup_sim.launch.py
# For Go2, use go2_description in place of g1_description.
```

G1 hardware and MuJoCo 4 load AMP and Evolution from the same [RL registry](robots/g1_description/config/ros2_control/rl.yaml). Both start inactive. In Studio, select Amp or Evolution, wait for **RL ready**, then click **Run**. Drag on the terrain with **Place Robot** to reset the robot or **Set Goal** to steer Evolution. Click **Stop** to cancel a goal. To use the separate terminal keyboard instead, pass `studio_teleop:=false` at launch and select AMP with `3` or Evolution with `4`. Evolution accepts one-shot odom goals on `/goal_pose` and keyboard or joystick steering on `/cmd_vel` in the same run. The [goal manager](robots/g1_description/config/goal_manager.yaml) publishes the active target on `/goal_reference`.

G1 starts in the [combined terrain arena](docs/mujoco4.md#综合训练场). Go2 starts on flat ground. Both support `flat`, `stairs` and `lio`. For G1, choose a [standalone course](docs/mujoco4.md#单项地形) such as `scene:=stepping_stones_horizontal` or `scene:=slope`. Use `perception:=height_scan` for ground truth (the G1 default) or `perception:=both mapping:=true` to compare simulated LiDAR mapping with ground truth. Use `show_height_scan:=true` or press `H` in Studio to display ground-truth sample points. With mapping enabled, `use_rviz:=true` opens the LiDAR map in RViz. Use `scene:=flat` for an empty plane. See [G1 Evolution and keyboard control](docs/mujoco4.md#g1-通过键盘使用-evolution) for startup and reset steps.

### 1. Read-Only Bringup (Safe Check Without Hardware Output)

For real hardware, source the environment in each Bash or Zsh terminal. It uses the workspace's Unitree messages and CycloneDDS on domain 0. The interface defaults to `enp8s0`. Pass a different interface name as the first argument if needed.

```bash
source src/legged_ros2/scripts/real/env_unitree.sh
ros2 launch go2_description bringup_rl.launch.py enable_lowlevel_write:=false
# Or for 29-DOF G1:
ros2 launch g1_description bringup_rl.launch.py enable_lowlevel_write:=false
```

### 2. Unitree Sim2Sim (G1 Flat-Ground AMP / Go2 in MuJoCo)

Set up the self-contained Unitree MuJoCo simulator (MuJoCo 3.3.6 + `unitree_sdk2` + `unitree_mujoco` inside `third_party/`):

```bash
src/legged_ros2/scripts/setup/unitree_sim.sh
```

Then run in separate terminals:

```bash
# Terminal 1: Start MuJoCo simulator (G1 29-DOF with optional elastic band)
src/legged_ros2/scripts/sim/run_unitree.sh g1 --elastic-band

# Terminal 2: Start ROS 2 control stack over CycloneDDS loopback
source src/legged_ros2/scripts/sim/env_unitree.sh
ros2 launch g1_description bringup_rl.launch.py enable_lowlevel_write:=true

# Terminal 3: Switch controllers and command velocity
source src/legged_ros2/scripts/sim/env_unitree.sh
ros2 control switch_controllers --activate stand_static_controller
ros2 control switch_controllers --deactivate stand_static_controller --activate amp_controller
ros2 topic echo /amp_controller/diagnostics
```

See [third_party/README.md](third_party/README.md#unitree-sim2sim) and [G1 Quick Start](docs/zh/getting-started/quick-start-g1.md#unitree-sim2sim) for full details.

### 3. Keyboard Teleop (No Gamepad Required)

Launch bringup with `enable_teleop:=false`, then run in another terminal:

```bash
ros2 launch g1_description keyboard_teleop.launch.py
# ros2 launch go2_description keyboard_teleop.launch.py
```

Press `Tab` to switch between English and Chinese, or launch with `language:=zh`.
Use `-` / `+` for linear speed and `[` / `]` for turn speed.
On a local X11 desktop, hold keys together (e.g. `W+A+Q`) and release them independently.
SSH, tmux and other plain terminals use a separate timeout for each key.
See the [Keyboard Teleop Guide](docs/zh/usage/keyboard-teleop.md).

### 4. Perception, Localization & GPU Elevation

```bash
src/legged_ros2/scripts/setup/perception.sh
# Optional GPU elevation environment
src/legged_ros2/scripts/setup/elevation_venv.sh
```

G1 and Go2 default to the local Livox driver. After sourcing the workspace, check the G1 onboard service with `ros2 run legged_unitree_hardware unitree_lidar status`. Stop the G1 onboard lidar service before starting the local driver. To keep the onboard service running, pass `sensors:=unitree` to both G1 sensor and localization launches. Neither launch switches robot services. Each robot description exposes `localization.launch.py` and `elevation.launch.py` with optional `use_rviz:=true`.

See [Localization, GPU Elevation & Offline Calibration](docs/zh/mapping/perception.md) and [Mapping Guide](docs/mapping.md).

---

## Documentation

| Topic | Link |
| --- | --- |
| Third-Party, Offline Setup & Unitree Sim2Sim | [third_party/README.md](third_party/README.md) |
| Installation Guide | [docs/installation.md](docs/installation.md) |
| Architecture & Module Responsibilities | [docs/architecture.md](docs/architecture.md) |
| Usage Guide | [docs/usage.md](docs/usage.md) |
| RL Policy Contract (`policy.yaml`) & Customization | [docs/rl_customization.md](docs/rl_customization.md) |
| Adding a New Robot / Vendor Hardware | [docs/add_new_robot.md](docs/add_new_robot.md) |
| Mapping & FAST-LIO 2 Setup | [docs/mapping.md](docs/mapping.md) |
| Chinese Documentation Portal | [docs/zh/index.md](docs/zh/index.md) |
