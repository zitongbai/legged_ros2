# 安装与环境配置

本页介绍在主机上安装 ROS 2、Unitree 消息包和 ONNX Runtime 的流程。

命令默认从 workspace 根目录执行，例如 `~/legged_ws`，而不是从仓库目录执行。

## 基础环境

推荐环境：

- Ubuntu 22.04 LTS
- ROS 2 Humble
- colcon
- rosdep
- Unitree ROS 2
- ONNX Runtime 1.22.0

先安装 ROS 2 Humble desktop/full 或等价环境，并加载：

```bash
source /opt/ros/humble/setup.bash
```

## 安装系统依赖

安装基础依赖：

```bash
sudo apt update
sudo apt install -y --no-install-recommends \
  build-essential \
  ca-certificates \
  git \
  libyaml-cpp-dev \
  pkg-config \
  python3-colcon-common-extensions \
  python3-rosdep \
  wget \
  ros-humble-ament-cmake \
  ros-humble-imu-tools \
  ros-humble-xacro \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-rosidl-generator-dds-idl
```

初始化 rosdep：

```bash
sudo rosdep init || true
rosdep update
```

## 准备 Unitree ROS 2

Go2/G1 的底层通信依赖 Unitree ROS 2。建议将它放在独立目录，并构建其内部 `cyclonedds_ws`：

```bash
cd ~
git clone --branch master --depth 1 https://github.com/unitreerobotics/unitree_ros2.git
```

Unitree ROS 2 的 setup 脚本可能默认 source ROS 2 Foxy。当前仓库使用 Humble，需要改成 Humble：

```bash
sed -i 's|source /opt/ros/foxy/setup.bash|source /opt/ros/humble/setup.bash|g' ~/unitree_ros2/setup.sh
sed -i 's|source /opt/ros/foxy/setup.bash|source /opt/ros/humble/setup.bash|g' ~/unitree_ros2/setup_local.sh
```

构建 Unitree 内部 CycloneDDS workspace：

```bash
source ~/unitree_ros2/setup_local.sh
cd ~/unitree_ros2/cyclonedds_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
```

后续根据场景选择：

```bash
source ~/unitree_ros2/setup_local.sh
```

或者实机：

```bash
source ~/unitree_ros2/setup.sh
```

## 获取 legged_ros2

```bash
mkdir -p ~/legged_ws/src
cd ~/legged_ws/src
git clone https://github.com/zitongbai/legged_ros2.git
```

如果你已经在本地开发目录中，可以直接使用当前仓库。

## 准备 ONNX Runtime

在仓库根目录运行以下命令，脚本会按主机架构安装到 `third_party/onnxruntime`。可加 `--tarball /path/to/archive.tgz` 离线安装。外部源码版本见 `deps.repos`。

```bash
cd ~/legged_ws/src/legged_ros2
scripts/setup/onnxruntime.sh
scripts/setup/mujoco4.sh
scripts/setup/mujoco_models.py
```

最后两个脚本用于[准备 MuJoCo 4 仿真](../../mujoco4.md)。只构建实机环境时可跳过这两个脚本，并在下方的构建命令后加 `--cmake-args -DBUILD_MUJOCO_SIM=OFF`。

如果已有的宇树工作区没有提供 `unitree_api`、`unitree_go` 和 `unitree_hg`，可在仓库根目录运行 `scripts/setup/unitree_msgs.sh`。它只从 `deps.repos` 选取 `unitree_ros2`，将三个消息包编译到当前工作区。雷达服务管理工具依赖 `unitree_api`。

## 构建 legged_ws

```bash
cd ~/legged_ws
source ~/unitree_ros2/setup_local.sh
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

> 实机环境下，构建通常仍可使用 `setup_local.sh`；运行实机节点时再切换为 `setup.sh`。

只构建部分包：

```bash
colcon build --symlink-install --packages-select legged_ros2_control
```

例如修改 RL 控制器和 Go2 配置后：

```bash
colcon build --symlink-install --packages-up-to go2_description
```

## 定位和高程图依赖

按[感知指南](../mapping/perception.md)运行 `scripts/setup/perception.sh` 编译定位依赖。需要 GPU 高程图时再单独运行 `scripts/setup/elevation_venv.sh`。

## 运行环境脚本

本地运行时根据场景手动 source 对应环境。

使用仓库自带的 Unitree MuJoCo 时，先运行一次 `scripts/setup/unitree_sim.sh`。仿真器和 ROS 节点使用独立终端。下列命令从仓库根目录执行，兼容 Bash 和 Zsh。

```bash
# 终端 1
./scripts/sim/run_unitree.sh go2

# 终端 2
source scripts/sim/env_unitree.sh
```

实机使用仓库内编译的 Unitree 消息包。每个 Bash 或 Zsh 终端从仓库根目录加载一次，默认使用网卡 `enp8s0` 和 ROS 域 0。

```bash
source scripts/real/env_unitree.sh
```

如果连接机器人的网卡名为 `eth0`，改用下面的命令。

```bash
source scripts/real/env_unitree.sh eth0
```

脚本只设置当前终端环境，不启动节点。实机与仿真请使用不同的终端。

## 验证安装

执行：

```bash
cd ~/legged_ws
source install/setup.bash
ros2 pkg list | grep legged
```

预期能看到：

- `legged_msgs`
- `legged_unitree_hardware`
- `legged_ros2_control`
- `legged_ros2_controller`
- `legged_rl_controller`
- `go2_description`
- `g1_description`
- `legged_mapping`

检查 Go2 broadcaster-only launch：

```bash
ros2 launch go2_description bringup_broadcasters.launch.py
```

如果只是验证模型、状态和 TF，优先使用 broadcaster-only 模式，因为它默认不向底层写低层命令。
