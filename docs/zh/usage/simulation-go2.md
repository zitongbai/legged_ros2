# Go2 仿真运行

本页说明如何配合 Unitree Mujoco 运行 Go2 仿真，并启动 `legged_ros2` 的控制栈。

## 前置条件

按[本地依赖说明](../../../third_party/README.md#unitree-sim2sim)构建 ROS 工作区，并在仓库根目录执行 `./scripts/setup/unitree_sim.sh`。使用手柄时，在 `third_party/unitree_mujoco/simulate/config.yaml` 中设置 `use_joystick: 1`。

## 启动仿真器

在仓库根目录执行以下命令，默认场景为 `scene.xml`。

```bash
./scripts/sim/run_unitree.sh go2
```

## 启动 Go2 控制栈

另开一个 Bash 或 Zsh 终端，在仓库根目录加载只使用本机回环接口的仿真环境。默认域为 1，若已设置 `ROS_DOMAIN_ID`，请确认与仿真器一致。

```bash
source scripts/sim/env_unitree.sh
ros2 launch go2_description bringup_rl.launch.py use_rviz:=true use_rqt_cm:=true
```

这会启动：

- 官方 `ros2_control_node`。
- `robot_state_publisher`。
- joint/IMU broadcaster。
- stand/sit static controller。
- RL controller。
- 可选 RViz 和 rqt controller manager。

## 控制器切换

默认关闭低层写入。若要驱动隔离的仿真器，先确认 ROS 域中没有实机，再显式开启写入。

无手柄时，启动控制栈时加上 `enable_teleop:=false`，在另一个已加载仿真环境的终端运行 `ros2 launch go2_description keyboard_teleop.launch.py`。按 `1` 站立，等待约 5 秒后按 `3` 切换 RL，使用 WASD 移动。详见[键盘遥控面板](keyboard-teleop.md)。

默认手柄按键：

```text
LB + A  -> 站立控制器
LB + B  -> 坐下控制器
LB + X  -> RL 控制器
LB + RB -> 停用运动控制器
```

速度指令会发布到 `cmd_vel`，RL controller 根据 `cmd_vel` 生成相应运动。

## 调试建议

先检查 controller：

```bash
ros2 control list_controllers
```

再检查硬件接口：

```bash
ros2 control list_hardware_interfaces
```

如果 controller 无法 configure，优先检查：

- `go2_description/config/ros2_control/broadcasters.yaml` 中的关节与 IMU 名称，以及 `rl.yaml` 中的 `imu_names`。
- URDF/Xacro 中的 `ros2_control` joint 和 sensor。
- Unitree Mujoco 是否已经启动。
- `ROS_DOMAIN_ID` 是否一致。

## 常见问题

仿真器和控制节点互相收不到消息时，通常是 DDS 环境或 `ROS_DOMAIN_ID` 不一致。

RL controller 启动后报 ONNX 或策略配置 错误时，检查：

```text
go2_description/config/rl_policy/policy.onnx
go2_description/config/rl_policy/policy.yaml
```

配置必须和模型导出的输入输出及训练预处理一致。
