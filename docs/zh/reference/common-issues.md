# 常见问题

本页整理运行 `legged_ros2` 时常见的错误和排查方向。

## 找不到包或 launch

现象：

```text
Package '<name>' not found
```

检查：

```bash
source /opt/ros/humble/setup.bash
source ~/legged_ws/install/setup.bash
ros2 pkg list | grep legged
```

如果包不存在，重新构建：

```bash
cd ~/legged_ws
colcon build --symlink-install
source install/setup.bash
```

## 仿真中收不到 Unitree 消息

优先检查 `ROS_DOMAIN_ID`：

```bash
echo $ROS_DOMAIN_ID
```

Unitree Mujoco 默认通常是：

```bash
export ROS_DOMAIN_ID=1
```

还要确认启动控制节点前 source 了：

```bash
source path/to/unitree_ros2/setup_local.sh
```

## 实机中收不到机器人消息

检查：

- PC 和机器人是否在同一网络。
- PC 网卡 IP 是否按 Unitree 文档配置。
- 是否 source 了 `unitree_ros2/setup.sh`。
- CycloneDDS 是否使用了连接机器人的网卡。
- CycloneDDS 是否绑定到了正确网卡。

## controller configure 失败

查看 controller：

```bash
ros2 control list_controllers
```

查看硬件接口：

```bash
ros2 control list_hardware_interfaces
```

常见原因：

- controller YAML 中 joint 名称不存在。
- URDF `ros2_control` 中没有对应 command/state interface。
- IMU 名称不匹配。
- pluginlib 注册名错误。
- 硬件接口初始化失败。

## RL 配置失败

先确认 `config/ros2_control/rl.yaml` 中的 `policy_config_path` 指向已安装的 `policy.yaml`。模型路径相对策略文件解析。Go2 和 G1 均自带模型。G1 默认使用 `config/rl_policy/amp_policy/policy.yaml`，请检查同目录下的 `policy.onnx` 和 `policy.onnx.data` 是否齐全。更新资源后重新构建并加载工作区。

核对模型端口名称、float32 类型、张量形状、观测顺序、每项历史长度、隐状态尺寸及输出关节数。模型频率必须与控制器频率一致。静态形状无法验证训练时的关节顺序，还需检查 `robot.joint_names`、默认姿态、IMU 坐标系、增益和速度范围。

## 控制器激活后保持阻尼

检查 G1 的 `/amp_controller/diagnostics`、`/evolution_controller/diagnostics` 或 Go2 的 `/rl_controller/diagnostics` 中的 `safety_reason` 和输入年龄，确认机器人状态与所有必需输入都已就绪。排除异常后停用再激活控制器。详情见[策略配置](../rl/customization.md)。

## RViz 中 TF 不完整

检查：

```bash
ros2 run tf2_tools view_frames
```

常见原因：

- `robot_state_publisher` 未启动。
- joint state broadcaster 未启动。
- description 中 link/joint 名称和配置不一致。
- mapping 场景中 FAST-LIO 的 `camera_init -> body` 未发布。
- 机器人配置中的脚部、锚点或雷达帧与 URDF 不匹配。

## 缺少里程计或高程图

确认从对应的机型描述包启动 `localization.launch.py` 与 `elevation.launch.py`，并在传感器和定位入口选择相同的 `sensors`。核对传感器配置中的 IMU 话题（原厂为 `/utlidar/imu_livox_mid360`，本机驱动为 `/livox/imu`）、`/Odometry`、`/joint_states` 和 `/cloud_registered_body` 的时钟与时间戳。

- 若未启用自动初始化，请在 RL 未激活且机器人静止落地时，按[感知指南](../mapping/perception.md)调用 `/robot_odom_bridge/reset_odom`。
- 若 `/odom` 正常但没有 `/height_scan`，检查点云帧、同一时刻的传感器 TF、包围盒范围和窗口真实覆盖率。

## 实机运行前的最低安全清单

- 先运行 broadcaster-only。
- 确认 joint state 和 IMU 正常。
- 确认 controller list 正常。
- 确认 Unitree 原生运动服务不会同时控制电机。
- 先激活 static controller。
- 再以小速度测试 RL。
- 随时准备停止 controller 或急停。
