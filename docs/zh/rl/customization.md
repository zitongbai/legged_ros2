# RL 策略部署

从 [Go2 策略配置](../../../robots/go2_description/config/rl_policy/policy.yaml) 或 [G1 平地 AMP 策略](../../../robots/g1_description/config/rl_policy/amp_policy/policy.yaml) 开始。两者都附带模型。G1 的 `policy.onnx` 与 `policy.onnx.data` 需放在同一目录。策略以 50 Hz 运行，单输入 `obs[1,495]` 按 6 项各 5 帧拼接，输出 `actions[1,29]`。每个目标角等于默认角加动作乘以 0.25。此策略无需高程图。

## 配置入口

在 `config/ros2_control/rl.yaml` 中设置 `policy_config_path`、单个 IMU、阻尼和话题名。频率必须等于 `1/model.dt`。策略文件中的相对路径以该文件所在目录为准，也支持 `package://`。

`policy.yaml` 的版本为 1。`robot.joint_names` 是策略关节顺序的唯一来源，默认姿态、增益、逐关节动作参数都按这个顺序填写。ONNX 维度一致无法证明语义一致。

- 向量观测按 YAML 声明顺序组装。每个 term 独立保存历史，首帧填满，从旧到新输出。`term_major` 按项拼接，`frame_major` 按帧拼接且各项历史长度必须相同。
- 动作可选限幅，再按 `scale` 和 `offset` 映射为关节位置。`last_action` 保存上次成功推理的原始输出。
- 模型使用 float32 和单批次。GRU、LSTM 分别配置一组、两组状态端口。参见[门控示例](../../../core/legged_rl_controller/test/fixtures/gated.yaml)和 [LSTM 示例](../../../core/legged_rl_controller/test/fixtures/lstm.yaml)。这些小模型仅供测试。

## 外部输入

- `cmd_vel` 使用 Twist，按接收时刻判定有效期。超时归零，速度范围在 `velocity_command.params.range` 中指定。
- `height_scan` 使用 HeightScan。生产端提供传感器 z 减地面 z 的原始高度差，单位米。网格中心由必填的 `center_offset_xy` 指定，AMP 为 `[0, 0]`，Evolution 为 `[1, 0]`，仅跟随偏航，按 `xy` 顺序从负到正排列，索引为 `y * size_x + x`。控制器核对 frame、分辨率、中心偏置和形状，减一次 `height_offset`，再按需限幅。[高程节点](../mapping/perception.md)与策略共享闭区间几何，`size_xy / resolution` 必须为整数。超时与门控以 `measurement_stamp` 为准，更新位姿时间不会刷新点云时间。
- `odom` 使用 Odometry，子坐标系为 `root_body`，线速度在该坐标系表达。`anchor_pose` 使用 PoseStamped，提供指定锚点在世界坐标系下的位姿。两者同时使用时世界坐标系必须相同。

## 离线参考轨迹

参见[完整配置](../../../core/legged_rl_controller/test/fixtures/tracking.yaml)和[轨迹片段](../../../core/legged_rl_controller/test/fixtures/motion.yaml)。轨迹文件指定 dt 或 fps、帧数、关节名、锚点名、逐帧关节位置与速度、世界系锚点位置和 XYZW 四元数。加载时按关节名重排。

`motion_command` 依次拼接各前瞻帧的 q 和 dq。`motion_anchor_pos_b` 和 `motion_anchor_ori_b` 使用当前实际锚点作为参考系。根节点直接使用里程计，其他锚点由外部提供。起始时只对齐位置和偏航，关节及位置线性插值，姿态使用 SLERP。每次成功推理后推进一个策略周期，末帧保持。

激活后用 `ros2 topic echo /rl_controller/diagnostics` 检查推理耗时、输入年龄和熔断原因。必需输入缺失或过期、机器人状态异常和推理异常会锁存阻尼。恢复输入后需先停用再重新激活。

## 平面目标观测

在向量输入的 `terms` 中按训练顺序放置以下项。该示例占 20 维，需要匹配的模型。

```yaml
- name: goal_xy_heading
  history: 5
  params: {max_distance: 2.0}
```

每个策略周期使用最新锚点偏航，将目标与锚点的世界平面位移旋转到局部坐标，按欧氏距离等比例截断，再拼接相对航向的正弦和余弦。顺序为 `[dx, dy, sin(Δyaw), cos(Δyaw)]`。不使用高度、横滚或俯仰。

G1 设置 `robot.anchor_body: torso_link`，在控制器 YAML 中指定 `anchor_pose_topic: anchor_pose_propagated`。锚点和目标的世界坐标系必须与 `goal_frame`（默认 `odom`）一致。控制器激活后等待新目标期间锁定首个有效锚点。重置里程计时桥接节点发布 `/robot_odom_bridge/odom_reset`，活动的目标策略进入阻尼保护。待定位恢复后重新激活并发送新目标。参见[两种目标来源](../usage/keyboard-teleop.md#平面目标模式)。
