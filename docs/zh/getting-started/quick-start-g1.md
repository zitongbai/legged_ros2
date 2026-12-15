# G1 快速启动

> G1 平地策略用于仿真验证，尚未做实机验证。所有启动模式默认关闭低层写入。

当前仓库已经包含 `g1_description` 和 `legged_unitree_hardware` 中的 G1 硬件接口实现。G1 的使用方式和 Go2 类似，但具体 policy、网络和安全流程需要按你的 G1 环境确认。

## 主要文件

G1 description：

```text
robots/g1_description
```

G1 硬件接口：

```text
hardware/legged_unitree_hardware/src/g1_system_interface.cpp
```

主要 launch：

```text
g1_description/launch/bringup_broadcasters.launch.py
g1_description/launch/bringup_static.launch.py
g1_description/launch/bringup_rl.launch.py
g1_description/launch/view_robot.launch.py
g1_description/launch/sensors.launch.py
g1_description/launch/lidar.launch.py
g1_description/launch/localization.launch.py
g1_description/launch/elevation.launch.py
```

## 查看模型

G1 的 RViz 和 MJCF 共用一套 STL 文件。首次构建前，在工作空间根目录运行 `src/legged_ros2/scripts/setup/mujoco_models.py` 准备网格，无需安装 MuJoCo。若已构建，准备网格后重新构建 `g1_description`。

```bash
source /opt/ros/humble/setup.bash
source ~/legged_ws/install/setup.bash
ros2 launch g1_description view_robot.launch.py
```

## 启动 broadcaster-only

此入口固定只读，拒绝 `enable_lowlevel_write:=true`。

```bash
source path/to/unitree_ros2/setup.sh
source ~/legged_ws/install/setup.bash
ros2 launch g1_description bringup_broadcasters.launch.py
```

检查：

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

## 启动静态控制

```bash
ros2 launch g1_description bringup_static.launch.py use_rviz:=true use_rqt_cm:=true
```

G1 的 [static.yaml](../../../robots/g1_description/config/ros2_control/static.yaml) 只定义站立控制器。键盘 `1` 和手柄 `LB + A` 对应站立，`2` 和 `LB + B` 均未绑定。静态和 RL 启动入口共用这份站立配置，详见[控制器配置](../architecture/system-overview.md#控制器配置)。

第一次实机测试时，应先确认 broadcaster-only 正常，再尝试 static controller。

## 启动 RL 控制

```bash
ros2 launch g1_description bringup_rl.launch.py use_rviz:=true use_rqt_cm:=true
```

RL 入口同时加载 `amp_controller`（键盘 `3`、手柄 `LB + X`）和 `evolution_controller`（键盘 `4`、手柄 `LB + Y`），两者初始均为 inactive。Evolution 依赖躯干位姿和高程图，使用速度遥控时还需 `goal_source:=cmd_vel`。下文演示无需感知的平地 AMP。部署时请将 [amp_policy](../../../robots/g1_description/config/rl_policy/amp_policy) 目录中的 `policy.yaml`、`policy.onnx` 和 `policy.onnx.data` 放在一起。可在 `config/ros2_control/rl.yaml` 中修改 `policy_config_path`。详见[策略配置](../rl/customization.md)。

## Unitree Sim2Sim

先按[依赖说明](../../../third_party/README.md#unitree-sim2sim)构建 ROS 工作区和仿真器。以下三个终端支持 Bash 和 Zsh，均从仓库根目录启动。只在隔离的本机仿真域中开启写入，确认没有实机或其他控制程序接入。默认使用 `lo` 和域 1，已有的 `ROS_DOMAIN_ID` 会保留。

**终端 1** 启动 G1 29 自由度场景。弹力带可以在控制器就绪前托住机器人。

```bash
./scripts/sim/run_unitree.sh g1 --elastic-band
```

**终端 2** 启动控制栈。使用命令行发送速度时，关闭手柄节点，避免它不断发布零速度覆盖指令。使用手柄时保留默认的 `enable_teleop:=true`。

```bash
source scripts/sim/env_unitree.sh
ros2 launch g1_description bringup_rl.launch.py enable_lowlevel_write:=true enable_teleop:=false
```

**终端 3** 无手柄时推荐打开[键盘遥控面板](../usage/keyboard-teleop.md)，按 `1` 站立，落地后按 `3` 切换 RL，解除支撑后用 WASD 移动。弹力带仍在 MuJoCo 窗口操作。

```bash
source scripts/sim/env_unitree.sh
ros2 launch g1_description keyboard_teleop.launch.py
```

如果选择手动发送命令，请先退出键盘面板。确认两个广播器均为 active，运动控制器为 inactive。看到 `/lowstate` 持续更新后按 Ctrl+C 结束频率检查，再激活站立控制器。

```bash
source scripts/sim/env_unitree.sh
ros2 control list_controllers
ros2 topic hz /lowstate
ros2 control switch_controllers --activate stand_static_controller
```

等待约 5 秒，让关节到达站立姿态。在 MuJoCo 窗口中逐次按 **8** 放长弹力带，直到双脚着地、躯干直立。在默认场景中实测从初始长度按 6 次、每次间隔约半秒即可，实际以落地姿态为准。按 **7** 可收短。静态控制器只跟踪关节姿态，过早完全卸载支撑会使机器人倾倒。保持部分支撑，回到终端 3 执行切换。

```bash
ros2 control switch_controllers --deactivate stand_static_controller --activate amp_controller
```

切换成功后在仿真窗口按一次 **9** 解除支撑。该键会切换弹力带状态，如果行走时机器人被拉回原点，请停止发送速度并确认弹力带已经解除。确认机器人能独立站稳、诊断显示 `safety_triggered: false`，再以 20 Hz 发送 5 秒前进指令。停止发布 0.5 秒后策略的速度指令归零。

```bash
ros2 topic echo /amp_controller/diagnostics --once
ros2 topic pub -r 20 -t 100 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
ros2 topic echo /sportmodestate --once --field position
```

诊断反映输入和推理状态，无法判断是否摔倒。同步观察仿真窗口和 `/sportmodestate` 的骨盆高度。若机器人已经倾倒，停止发布指令，退出控制栈和仿真器后从带支撑的初始状态重试。

## 注意事项

- G1 自由度和 Go2 不同，不能直接使用 Go2 policy。
- `policy.yaml` 的 `robot.joint_names` 必须和训练导出顺序一致。
- 实机运行前确认 Unitree G1 底层通信、网络、急停和安全支撑。
- 如果只是检查模型或状态，优先使用 `bringup_broadcasters.launch.py`。
