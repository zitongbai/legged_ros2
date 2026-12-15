# G1 和 Go2 的 MuJoCo 4 平地仿真

使用 ROS 2 Humble、MuJoCo 4.1.0 和现有 ONNX 策略。仿真入口只加载
`legged_sim_hardware/SimSystemInterface`，通过 `/sim/low_state` 和 `/sim/low_cmd`
与独立仿真进程通信。原有 Unitree 入口、MuJoCo 3.3.6 和实机默认写入设置保持不变。

## 准备工作

在工作空间根目录下使用 Bash。先完成[基础依赖安装](installation.md)，包括 ONNX Runtime
和 Unitree 消息包。仿真器的编译依赖包括 `libglfw3-dev` 和 `libyaml-cpp-dev`。
下载使用 `curl`，模型生成和一致性测试另需 `python3-numpy`、`python3-scipy`、`xacro`。

```bash
source /opt/ros/humble/setup.bash
src/legged_ros2/scripts/setup/mujoco4.sh
src/legged_ros2/scripts/setup/mujoco_models.py
colcon build --symlink-install
source install/local_setup.bash
```

- 离线时为第一个脚本加 `--tarball /path/to/mujoco-4.1.0-linux-x86_64.tar.gz`，按主机选择架构。为第二个脚本加 `--offline /path/to/cache`，缓存下应有 `g1/meshes/` 和 `go2/assets/`。脚本会检查 SHA-256，拒绝覆盖哈希不同的本地文件。
- 默认使用仓库下的 `third_party/mujoco-4.1.0`。如用 `MUJOCO_VERSION` 安装其他 4.x，请在构建和测试前设置 `MUJOCO4_ROOT` 为对应安装根目录。若仅构建实机环境，可跳过以上两个安装脚本并给构建命令附加 `--cmake-args -DBUILD_MUJOCO_SIM=OFF`。恢复仿真时显式改回 `ON`。

## 启动与控制

在两个终端中分别执行以下环境设置。使用独立的本机域，每个域只运行一台仿真机器人。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=195
```

在终端一启动 G1，Go2 则将包名改为 `go2_description`。

```bash
ros2 launch g1_description bringup_sim.launch.py
```

终端二确认广播器 active、运动控制器 inactive 后执行以下切换。

```bash
ros2 control list_controllers
ros2 control switch_controllers --activate stand_static_controller --strict
sleep 5.2
ros2 control switch_controllers --deactivate stand_static_controller --activate rl_controller --strict
ros2 topic echo /rl_controller/diagnostics --once
```

确认 `safety_triggered: false` 后再解除保持。G1 的固定目标 PD 无法可靠维持自由平衡。
仅在静态控制器工作时解除保持可能导致摔倒。

```bash
ros2 service call /sim/set_hold std_srvs/srv/SetBool "{data: false}"
ros2 topic pub -r 30 --times 180 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.30}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

复位时先保持并停用策略。复位会清除仿真器内的指令，恢复 `policy_pose` 和配置中的吊绳开关。控制器内部的策略历史需要重新激活 RL 才能重置。复位后可重复上述切换步骤。

```bash
ros2 service call /sim/set_hold std_srvs/srv/SetBool "{data: true}"
ros2 control switch_controllers --deactivate rl_controller --strict
ros2 service call /sim/reset std_srvs/srv/Trigger "{}"
```

- 以 `headless:=false` 打开 GLFW 窗口。若 GLX 无法创建窗口且系统装有 Mesa，可在启动终端执行 `export __GLX_VENDOR_LIBRARY_NAME=mesa LIBGL_ALWAYS_SOFTWARE=1`。软件渲染可能降低运行频率。
- 左键旋转、右键平移、滚轮缩放，双击选中后按 Ctrl 拖拽施力。空格切换保持，Backspace 复位，B 切换弹性吊绳，Esc 退出。也可调用 `/sim/set_elastic_band`（`std_srvs/srv/SetBool`）。吊绳只提供竖直拉力。保持期间冻结物理积分，控制器、状态发布和时钟仍运行。
- 通过 `config_file:=/绝对路径/mujoco.yaml` 选用自定义配置。默认物理 1 kHz，状态 500 Hz，过期 100 ms 的命令清零。将 `sim.publish_clock` 改为 `true` 时，启动文件同步配置控制器、插件和状态发布器使用仿真时间。每个域只允许一个时钟源。
- `/sim/root_pose` 仅供观测。主 IMU 经 `/imu_state_broadcaster/imu` 输出，G1 另有 `/imu_in_torso/data`。本阶段没有地形扫描、里程计或雷达数据。

## 模型维护

[G1 Rev 1.0 和 Go2 专用生成器](../tools/unitree_mjcf/generate_mjcf.py)固定宇树官方 XML 的提交和 SHA-256，按本地展开的 URDF/Xacro 重建运动链、合并固定链接惯量、设置碰撞和关节限位，按策略的关节名设置初态。每个受控关节绑定一个单位传动比的力矩电机。IMU 需要同一 site 的姿态、角速度和加速度传感器。网格清单和许可证位于各机型的 `mjcf/` 下。

| 机型 | 官方基准 | 本地选择 |
| --- | --- | --- |
| G1 | [29 DOF Rev 1.0](https://github.com/unitreerobotics/unitree_ros/blob/42af0795621533717003885bdcbe1c88266a1ce4/robots/g1_description/g1_29dof_rev_1_0.xml) | 33.34114202 kg，固定橡胶手，踝关节及腰 roll/pitch 35 N·m |
| Go2 | [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco/blob/1a37b051a10be723405b7ed6dc839361af036d88/unitree_robots/go2/go2.xml) | 16.166 kg，小腿 35.55 N·m，后腿大腿范围 [-1.5708, 3.4907] rad |

G1 的实机手型尚未确认。两台机器人的 `armature=0.01` 是仿真假设，未做实机参数辨识。当前实施位置与力矩限位，未额外执行 URDF 速度限幅。

修改 Xacro 或策略默认姿态后，在已加载工作空间的环境中按需重新生成对应机器人并复测。离线时为生成命令加 `--source /path/to/official.xml`。日常运行直接加载已生成的 `robot.xml`。

```bash
src/legged_ros2/tools/unitree_mjcf/generate_mjcf.py g1
src/legged_ros2/tools/unitree_mjcf/generate_mjcf.py go2
colcon build --symlink-install
source install/local_setup.bash
python3 -m pytest -q src/legged_ros2/test/test_mujoco_models.py
```

一致性测试通过独立的 C++ 探针读取 MuJoCo 编译结果，每台机器人对照 102 组姿态，包括刚体、IMU、足底和总质心，并校验限位与启动插件选择。
