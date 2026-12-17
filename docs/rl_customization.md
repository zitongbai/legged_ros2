# Deploying an ONNX policy

Start from [Go2](../robots/go2_description/config/rl_policy/policy.yaml) or the [G1 flat-ground AMP policy](../robots/g1_description/config/rl_policy/amp_policy/policy.yaml). Both include trained models. Keep the G1 AMP export and its external weights (`policy.onnx.data`) together. At 50 Hz it maps a single `obs[1,495]` tensor to `actions[1,29]` with five frames per term and a 0.25 action scale. Verify the tensor names, preprocessing, gains and joint order against the actual export.

[G1 Evolution](../robots/g1_description/config/rl_policy/evolution_policy/policy.yaml) includes the ONNX actor with embedded vector normalization. Its inputs are `obs[1,485]` and `actor_terrain[1,1,21,33]`. The output is `actions[1,29]`. Hardware RL and [MuJoCo 4](mujoco4.md) load both G1 policies inactive. AMP can run without perception. Enable localization and elevation before switching to Evolution.

For policies that require perception, include the controller name in `perception_controllers` in both teleop profiles. The keyboard and joystick query `/<controller>/check_perception` before requesting a switch. The controller checks the latest required perception inputs with the policy's frame, grid and timeout rules. Direct controller manager requests bypass this precheck. Runtime faults still latch damping.

## Configuration

G1 uses `amp_controller` and `evolution_controller`. Go2 uses `rl_controller`. Set `<controller>.ros__parameters.policy_config_path` in `config/ros2_control/rl.yaml`. The MJCF generator uses `default_rl_controller` in `config/launch.yaml` to select the initial pose. The plugin resolves `package://` locations. Relative paths in the policy file resolve from its directory. Set one IMU name and make the controller frequency equal to `1/model.dt`.

* Schema 1 uses `robot.joint_names` as the policy order. Every array of joint defaults, stiffness, damping, action scales or offsets follows that order. ONNX shape checks cannot verify joint semantics.
* Each vector input concatenates its terms in YAML order. Terms support scalar or per-coordinate scale, optional clipping before scaling and independent histories. History resets by filling every slot with the first sample. The order is oldest to newest. With `term_major`, all samples of a term are adjacent. With `frame_major`, all terms must have the same history length.
* Supported terms are `base_ang_vel`, `base_lin_vel`, `projected_gravity`, `root_local_rot_tan_norm`, `velocity_command`, `goal_xy_heading`, `joint_pos`, `joint_pos_rel`, `joint_vel`, `last_action` and the motion terms below. Velocity bounds and timeout are specified in the velocity term. Joystick scaling lives in `config/joystick_teleop.yaml`. Each robot description passes its own `config/keyboard_teleop.yaml` to the shared `legged_teleop` launch.
* Position targets equal the optionally clipped action multiplied by scale, plus offset. `last_action` holds the raw successful output.
* Model ports are float32, batch one. A dynamic batch dimension is accepted. The recurrent state layout is [layers, 1, hidden]. See the small [single-state and gate](../core/legged_rl_controller/test/fixtures/gated.yaml) and [LSTM](../core/legged_rl_controller/test/fixtures/lstm.yaml) fixtures. These graphs test the runtime and cannot control a robot.

## Input contracts

| Topic | Message | Contract |
| --- | --- | --- |
| `cmd_vel` | geometry_msgs/Twist | Local receipt time, linear x/y and angular z. Stale commands become zero. |
| `height_scan` | legged_msgs/HeightScan | Stamped sensor frame, matching resolution and required `center_offset_xy`, ordering `xy`, data at `y * size_x + x` in metres. |
| `odom` | nav_msgs/Odometry | Parent frame is the world frame. Child frame must match `root_body`. Linear velocity is in that child frame. |
| `anchor_pose` | geometry_msgs/PoseStamped | Pose of the configured anchor in the world frame. Use the same parent frame as odometry. |

Use a shared ROS clock for stamped topics. A grid covers the yaw-aligned sensor plane from negative to positive x/y. Each cell contains sensor z minus ground z along world vertical. The policy subtracts `height_offset` once and optionally clips. The optional gate is 1 on the first inference using a new `measurement_stamp`. Timeout uses that same acquisition time, including when pose timestamps advance.

## Offline tracking

See the complete [tracking configuration](../core/legged_rl_controller/test/fixtures/tracking.yaml) and [motion file](../core/legged_rl_controller/test/fixtures/motion.yaml). Load a short YAML clip with either `dt` or `fps`, an exact joint set, `anchor_body`, `num_frames`, and arrays for positions, velocities, world anchor positions and XYZW quaternions. Rows follow the clip's joint order. The player reorders them at load time.

For each lookahead, `motion_command` contributes q then dq. The other terms are `motion_anchor_pos_b` and `motion_anchor_ori_b`. When anchor and root coincide, odometry supplies the pose. Otherwise provide the configured body via PoseStamped. The player aligns translation and yaw to the first valid sample, interpolates linearly and with SLERP, advances by model dt on success and holds the last frame.

Read `/amp_controller/diagnostics` or `/evolution_controller/diagnostics` on G1 or `/rl_controller/diagnostics` on Go2 while active. Ages of -1 indicate missing or unused data. A latched error requires a deactivate/activate cycle after its cause has cleared.

For a goal-conditioned model, use `{name: goal_xy_heading, history: 5, params: {max_distance: 2.0}}` at the trained vector offset. Each sample contains yaw-local XY displacement with radial clipping, followed by sine and cosine of relative heading. Set G1's `anchor_pose_topic` to `anchor_pose_propagated`. Both poses must use `goal_frame` (default `odom`). The controller expects a fresh `PoseStamped` stream on `goal_topic` (default `goal_reference`) within `goal_timeout_s` (0.5 s), including after activation. A robot can opt into the shared manager with `config/goal_manager.yaml`. Set `session_topic` to `<controller>/goal_session` (transient-local Header with activation stamp and frame, empty frame on deactivation). The manager handles one-shot `goal_pose` and streaming `cmd_vel` inputs. The existing AMP policy keeps its velocity input.
