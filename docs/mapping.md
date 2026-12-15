# MID-360 localization and elevation

Build from the ROS 2 Humble workspace root after building the control stack.

```bash
cd ~/deploy_ws
source /opt/ros/humble/setup.bash
source ~/repos/unitree_ros2/cyclonedds_ws/install/setup.bash
src/legged_ros2/scripts/setup/perception.sh
src/legged_ros2/scripts/setup/elevation_venv.sh
```

The perception script imports only Livox-SDK2, livox_ros_driver2 and FAST_LIO from `deps.repos`. The vendor source trees stay under `third_party/`. Build products go to the workspace `build/` and `install/` directories. Only the elevation process loads `.venv_elevation`.

Rebuild older installations with `src/legged_ros2/scripts/setup/perception.sh` to isolate the SDK's bundled spdlog from ROS 2. This resolved a shutdown crash in offline tests. Check shutdown with live data separately. Local inversions of point timestamps were observed on hardware. Validate motion compensation before relying on dynamic scans.

## Start perception

Choose the sensor source before starting localization. A robot launch owns the local driver. Localization and calibration only consume messages. Neither switches robot services or motion modes.

**Stop the onboard G1 lidar service and verify its topics have stopped before starting the default local driver.** To keep the onboard service, select `sensors:=unitree` in both launches.

| Source | Sensor launch | Localization launch | Profile under the robot's `config/sensors/` |
| --- | --- | --- | --- |
| G1 local (default) | `ros2 launch g1_description sensors.launch.py` | `ros2 launch g1_description localization.launch.py` | `livox.yaml` |
| G1 onboard | `ros2 launch g1_description sensors.launch.py sensors:=unitree` (torso IMU adapter only) | `ros2 launch g1_description localization.launch.py sensors:=unitree` | `unitree.yaml` |
| Go2 local | `ros2 launch go2_description sensors.launch.py` | `ros2 launch go2_description localization.launch.py` | `livox.yaml` |

For the local driver alone, use `ros2 launch g1_description lidar.launch.py` or `ros2 launch go2_description lidar.launch.py` instead of the sensor launch. Check the addresses in the [G1 network file](../robots/g1_description/config/sensors/MID360_config.json) or [Go2 network file](../robots/go2_description/config/sensors/MID360_config.json). Override them with `mid360_config:=/path/to/MID360_config.json` on the driver launch only. Keep driver extrinsics at zero.

Use only one primary driver per device. After sourcing the installed workspace on a domain with one robot, use `ros2 run legged_unitree_hardware unitree_lidar status` to inspect the onboard service. Stop dependent applications and explicitly select `disable` before starting a local driver. Stop the local driver before using `enable` to restore the onboard service. Verify IMU and cloud delivery after switching. Skip the drivers for bag replay.

Source `~/deploy_ws/install/setup.bash` in each terminal. Run one line per terminal, skipping the first if the robot already publishes joint states and TF.

```bash
ros2 launch g1_description bringup_broadcasters.launch.py
ros2 launch g1_description localization.launch.py use_rviz:=true
ros2 launch g1_description elevation.launch.py publish_debug_cloud:=true
```

For Go2, substitute `go2_description`. The broadcaster entry is always read-only. The robot wrappers supply paths under `config/perception/` and accept `config_file:=/path/to/file.yaml`. The generic mapping launch requires paths for both `config_file` and `sensors`. The generic elevation launch needs only `config_file`. Neither resolves a robot name.

RViz is optional and off by default. G1 localization uses `rviz2/localization.rviz` with fixed frame `odom`. Start the broadcasters and wait for automatic initialization to see the robot and registered scans together. For lidar-only inspection before initialization, switch to `camera_init`, the default on Go2. Elevation with `use_rviz:=true` loads `rviz2/elevation.rviz` with fixed frame `odom` and enables the debug cloud unless overridden. Both wrappers accept `rviz_config:=/path/to/view.rviz`.

The sensor and localization launches share the default profile in `config/launch.yaml`. The local Livox cloud and the Xacro model both use `lidar_cloud_frame` from `config/calibration/lidar_extrinsics.yaml`. Pass the same `lidar_extrinsics_file` to sensors and bringup if overriding it. The Livox IMU header still uses `livox_frame`.

| File | Settings |
| --- | --- |
| `localization.yaml` | Root and anchor frames, foot contacts, automatic initialization, optional TF and topic names |
| `elevation.yaml` | Required scan and body frames, optional body boxes, sensor frames and topics, map and scan geometry |

Localization starts FAST-LIO and `robot_odom_bridge_node`. The `sensors` argument selects a named profile from the robot’s `config/sensors/` directory or an absolute YAML path. Pass the same profile path to `recorder.py` or `web_tool.py` with `--sensors`. Recalibrate after changing the fixed head angle. Override the FAST-LIO configuration with `fast_lio_config` and its minimum range with `preprocess_blind` in metres. By default, `auto_init_on_startup:=auto` uses the robot configuration. G1 and Go2 initialize automatically. Keep RL inactive and the robot stationary with its feet on the ground during initialization. The bridge checks IMU stability but cannot detect ground contact. Pass `auto_init_on_startup:=false` when suspended. Use the reset service below only for manual initialization or to reset the origin under the same conditions.

```bash
ros2 service call /robot_odom_bridge/reset_odom std_srvs/srv/Trigger '{}'
ros2 topic echo --once /anchor_pose
ros2 topic hz /height_scan
```

G1 uses the Evolution window by default, centered 1 m forward along torso yaw. Set `center_offset_xy` to `[0.0, 0.0]` for AMP Perceptive. Match the deployed policy's offset. The `/legged_elevation/valid_ratio` topic (`std_msgs/msg/Float32`) reports the observed, finite fraction of the sampling window from 0 to 1, including samples rejected for insufficient coverage. Frames dropped before sampling produce no ratio.

The bridge publishes `odom` to the robot root and a separate `odom` to `camera_init` branch. Inspect `/cloud_registered` and `/legged_elevation/debug_cloud` in RViz with fixed frame `odom`. A finite inpainted map still needs sufficient observed cells to produce a scan.

See the [configuration and calibration guide](zh/mapping/perception.md) for custom windows, IMU frame checks and offline replay.

### G1 high-rate sampling

G1 uses the pinned FAST_LIO fork and a local `config/perception/fast_lio.yaml`.
When upgrading an old checkout, remove or update `third_party/FAST_LIO`, then
run the perception setup script, rebuild the description package and source the
updated workspace. The independent IMU
propagator consumes scan-end corrections and raw IMU. The bridge publishes
`/anchor_pose_propagated` through a rigid sensor transform without adding TF.
The GPU fuses scans at 10 Hz. Pose events resample the CPU snapshot at a
target of 100 Hz. HeightScan carries both the pose stamp and original cloud
measurement stamp. Subscribe best-effort. To revert, pass
`enable_imu_propagation:=false` to localization and `sampling_mode:=on_scan`
to elevation. Go2 retains scan-triggered sampling.

For a local Livox run use `bash src/legged_ros2/scripts/real/record_open_loop.sh`
in a sourced terminal. See the [recording guide](zh/mapping/perception.md#g1-高频位姿与开环录包)
for the recorded topic manifest and output layout.
