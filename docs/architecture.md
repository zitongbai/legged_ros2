# Runtime architecture

Package names remain stable across nested source directories. Build and source the workspace as described in [Installation](installation.md).

| Source | Responsibility |
| --- | --- |
| `core/legged_msgs` | HeightScan and RLDiagnostics contracts |
| `core/legged_ros2_control` | Common joint and IMU storage, input checks, effort limits, Joy layout |
| `tools/legged_teleop` | Controller switching, keyboard, joystick and planar goal adapter |
| `core/legged_ros2_controller` | Ordered loaned interfaces, controller lifecycle and static poses |
| `core/legged_rl_controller` | ROS-independent policy library and ros2_control plugin |
| `hardware/legged_unitree_hardware` | Unitree message conversion, motor indices, CRC, joystick bridges and shared launch |
| `robots/go2_description`, `robots/g1_description` | Xacro, launch entry points, controller parameters, teleop and policy assets |
| `perception/legged_mapping` | LiDAR and ground TF utilities |

## Startup

```bash
source /opt/ros/humble/setup.bash
source ~/repos/unitree_ros2/cyclonedds_ws/install/setup.bash
source install/setup.bash
ros2 launch go2_description bringup_rl.launch.py enable_lowlevel_write:=false
```

Each description exposes `bringup_broadcasters.launch.py`, `bringup_static.launch.py` and `bringup_rl.launch.py`. They share [bringup.launch.py](../hardware/legged_unitree_hardware/launch/bringup.launch.py). Broadcast-only bringup rejects low-level writes. Static and RL bringup require explicit opt-in for writes. RViz and rqt are disabled by default. Broadcasters start active. Static and RL controllers start inactive. G1 hardware and MuJoCo 4 load both AMP and Evolution from the [same registry](../robots/g1_description/config/ros2_control/rl.yaml).

Each robot keeps three ROS parameter files under `config/ros2_control/`. [Shared controller setup](../robots/legged_description/legged_description/controllers.py) passes them to `ros2_control_node` in order and rejects duplicate controller declarations across files.

| Entry | Files loaded in order |
| --- | --- |
| `bringup_broadcasters.launch.py` | `broadcasters.yaml` |
| `bringup_static.launch.py` | `broadcasters.yaml`, `static.yaml` |
| `bringup_rl.launch.py`, `bringup_sim.launch.py` | `broadcasters.yaml`, `static.yaml`, `rl.yaml` |

Edit the manager update rate and both broadcasters in `broadcasters.yaml`. Edit poses and gains in `static.yaml`. G1 provides stand only, while Go2 provides stand and sit. Keep the RL plugin and policy path in `rl.yaml`.

```mermaid
flowchart LR
    State["/lowstate"] --> HW["Unitree hardware plugin"]
    HW -->|read| CM["controller_manager / ros2_control_node"]
    CM -->|update| C["StaticController or LeggedRLController"]
    C -->|joint commands| CM
    CM -->|write| HW
    HW -->|enabled and healthy| Cmd["/lowcmd"]
    Bridge["Go2 or G1 joy bridge"] -->|/joy| Teleop["joystick_teleop_node"]
    Teleop -->|switch_controller| CM
    Teleop -->|/cmd_vel| C
    Inputs["HeightScan, Odometry, PoseStamped"] --> C
    C -->|RLDiagnostics| D["/amp_controller/diagnostics or /evolution_controller/diagnostics (G1), /rl_controller/diagnostics (Go2)"]
```

## Data ownership and failure handling

* The official controller manager drives read, update and write. A dedicated hardware executor stores LowState with its steady-clock arrival time in a realtime buffer. Missing, invalid or stale state inhibits output. The default timeout is 0.1 s. A bad state also invalidates the exported position and IMU sample.
* Joint interfaces are bound by name during activation. The driver maps joint names to motor indices. Static and RL controllers issue their damping command before releasing the interfaces.
* The ROS adapter only subscribes to inputs requested by the policy. It takes one snapshot per update, calls synchronous inference, writes targets and attempts a nonblocking diagnostic publish. The scan pointer is borrowed until the next snapshot.
* [Policy](../core/legged_rl_controller/src/core/policy.cpp) owns the observation histories, trajectory cursor, ONNX state and fault latch. It preallocates buffers at configuration. ONNX Runtime execution time depends on the model and host. Monitor inference and whole-step timings against the actual control period.
* A stale velocity command becomes zero. Missing required perception or localization, invalid state or failed inference latches damping. Restore valid inputs and deactivate then reactivate the controller to restart from clean history and state.

See [Policy integration](rl_customization.md) for tensor layouts, timeouts and reference data. `legged_mapping` publishes root odometry and anchor pose. `legged_elevation` fuses body clouds and publishes the policy grid on each accepted scan.
