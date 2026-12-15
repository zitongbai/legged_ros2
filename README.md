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
| `core/legged_msgs` | Custom interface messages (`HeightScan.msg`, `RLDiagnostics.msg`) |
| `core/legged_ros2_control` | Vendor-agnostic `LeggedSystemInterface` base class, `joy_mapping`, and `legged_teleop_node` |
| `core/legged_ros2_controller` | `LeggedController` base class, zero-allocation `JointInterface`, and `StaticController` (stand on both robots, sit on Go2) |
| `core/legged_rl_controller` | Pure C++ `legged_rl_core` engine + thin `LeggedRLController` ROS 2 plugin + `gtest` suite |
| `hardware/legged_unitree_hardware` | Unitree Go2/G1 `SystemInterface` plugins, CRC, Joy bridges, and shared `bringup.launch.py` |
| `perception/legged_mapping` | FAST-LIO input configuration and ground-aligned odometry bridge |
| `perception/legged_elevation` | GPU elevation mapping and height-scan integration |
| `robots/{go2,g1,legged}_description` | URDF/Xacro, launch entry points, controller/teleop YAML, and RL policy bundles |
| `tools/legged_keyboard_teleop` | Keyboard teleop utility for switching controllers and sending `/cmd_vel` |
| `scripts/` | Reproducible third-party, vendor message, perception, and Unitree Sim2Sim setup/run scripts |
| `third_party/` | Local untracked vendor checkouts & runtimes (`COLCON_IGNORE` tracked; managed via `deps.repos`, `unitree_sim.repos`, and `scripts/`) |

---

## Quick Start (Self-Contained Build & Test)

Run all commands from your ROS 2 workspace root (e.g., `~/deploy_ws`) after installing the [prerequisites](docs/installation.md):

```bash
# 1. Install ONNX Runtime into third_party/onnxruntime/ (auto-detects x86_64 / aarch64)
src/legged_ros2/scripts/setup_third_party.sh

# 2. Fetch and build pinned Unitree ROS 2 message packages into workspace install/
src/legged_ros2/scripts/build_unitree_msgs.sh

# 3. Build this repository's packages
source /opt/ros/humble/setup.bash
colcon build --symlink-install

# 4. Run unit tests and linters
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 colcon test --return-code-on-test-failure
colcon test-result --verbose
```

For offline installation or custom ONNX Runtime paths, see [third_party/README.md](third_party/README.md).

---

## Common Workflows

### 1. Read-Only Bringup (Safe Check Without Hardware Output)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch go2_description bringup_rl.launch.py enable_lowlevel_write:=false
# Or for 29-DOF G1:
ros2 launch g1_description bringup_rl.launch.py enable_lowlevel_write:=false
```

### 2. Unitree Sim2Sim (G1 Flat-Ground AMP / Go2 in MuJoCo)

Set up the self-contained Unitree MuJoCo simulator (MuJoCo 3.3.6 + `unitree_sdk2` + `unitree_mujoco` inside `third_party/`):

```bash
src/legged_ros2/scripts/setup_unitree_sim.sh
```

Then run in separate terminals:

```bash
# Terminal 1: Start MuJoCo simulator (G1 29-DOF with optional elastic band)
src/legged_ros2/scripts/run_unitree_sim.sh g1 --elastic-band

# Terminal 2: Start ROS 2 control stack over CycloneDDS loopback
source src/legged_ros2/scripts/env_unitree_sim.sh
ros2 launch g1_description bringup_rl.launch.py enable_lowlevel_write:=true

# Terminal 3: Switch controllers and command velocity
source src/legged_ros2/scripts/env_unitree_sim.sh
ros2 control switch_controllers --activate stand_static_controller
ros2 control switch_controllers --deactivate stand_static_controller --activate rl_controller
ros2 topic echo /rl_controller/diagnostics
```

See [third_party/README.md](third_party/README.md#unitree-sim2sim) and [G1 Quick Start](docs/zh/getting-started/quick-start-g1.md#unitree-sim2sim) for full details.

### 3. Keyboard Teleop (No Gamepad Required)

Launch bringup with `enable_teleop:=false`, then run in another terminal:

```bash
ros2 run legged_keyboard_teleop keyboard_teleop g1   # or: go2
```

See [Keyboard Teleop Guide](docs/zh/usage/keyboard-teleop.md).

### 4. Perception, Localization & GPU Elevation

```bash
src/legged_ros2/scripts/build_perception.sh
```

G1 and Go2 default to the local Livox driver. Stop the G1 onboard lidar service before starting the local driver. To keep the onboard service running, pass `sensors:=unitree` to both G1 sensor and localization launches. Neither launch switches robot services. Each robot description exposes `localization.launch.py` and `elevation.launch.py` with optional `use_rviz:=true`.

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
