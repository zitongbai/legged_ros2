# 常用命令

本页记录开发和运行中常用命令。默认从 workspace 根目录 `~/legged_ws` 执行。

## 环境

```bash
source /opt/ros/humble/setup.bash
source path/to/unitree_ros2/setup_local.sh
source install/setup.bash
```

实机环境（Bash 或 Zsh，默认网卡 `enp8s0`，可传入其他网卡名）

```bash
source src/legged_ros2/scripts/real/env_unitree.sh
```

仿真环境（Bash 或 Zsh）

```bash
source src/legged_ros2/scripts/sim/env_unitree.sh
```

## 构建

全部构建：

```bash
colcon build --symlink-install
```

单包构建：

```bash
colcon build --symlink-install --packages-select legged_ros2_control
```

RL 相关构建：

```bash
colcon build --symlink-install --packages-up-to go2_description
```

## 测试

```bash
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 colcon test --return-code-on-test-failure
colcon test-result --verbose
source install/local_setup.bash
python3 -m pytest -q src/legged_ros2/test src/legged_ros2/tools/legged_calibration/test
```

## Go2 启动

broadcaster-only：

```bash
ros2 launch go2_description bringup_broadcasters.launch.py
```

静态控制：

```bash
ros2 launch go2_description bringup_static.launch.py use_rviz:=true use_rqt_cm:=true
```

RL 控制：

```bash
ros2 launch go2_description bringup_rl.launch.py use_rviz:=true use_rqt_cm:=true
```

## G1 启动

```bash
ros2 launch g1_description bringup_broadcasters.launch.py
ros2 launch g1_description bringup_static.launch.py use_rviz:=true use_rqt_cm:=true
ros2 launch g1_description bringup_rl.launch.py use_rviz:=true use_rqt_cm:=true
```

默认不写低层命令。G1 默认使用 29 自由度平地策略 [g1_amp_flat](../../../robots/g1_description/config/rl_policy/amp_policy/policy.yaml)。仿真步骤见 [G1 快速启动](../getting-started/quick-start-g1.md)。入口参数是 `config/ros2_control/rl.yaml` 中的 `policy_config_path`。

## controller 检查

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 control list_hardware_components
```

## topic 检查

```bash
ros2 topic list
ros2 topic echo /joint_states
ros2 topic echo /cmd_vel
ros2 topic echo /amp_controller/diagnostics  # G1 AMP
ros2 topic echo /evolution_controller/diagnostics  # G1 Evolution
ros2 topic echo /rl_controller/diagnostics   # Go2
```

## TF 检查

```bash
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo odom base
```

## 定位与高程图

分别准备传感器、机器人 TF 和关节状态。定位本身只订阅数据。Go2 外接雷达先在独立终端运行 `ros2 launch go2_description sensors.launch.py`。

```bash
ros2 launch go2_description localization.launch.py use_rviz:=true
ros2 launch go2_description elevation.launch.py publish_debug_cloud:=true
```

G1 默认使用本机 Livox。先手动关闭原厂雷达服务并确认话题停止，再运行 `ros2 launch g1_description sensors.launch.py`。定位和高程图命令中的包名也替换成 `g1_description`。需要地面对齐的高程视图时，将 `use_rviz:=true` 移到高程入口。保留原厂服务时，传感器和定位命令都需追加 `sensors:=unitree`。可传入 `config_file:=/绝对路径/配置.yaml` 覆盖机型配置。服务切换、初始化和离线标定见[感知指南](../mapping/perception.md)。
