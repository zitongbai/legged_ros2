# G1 和 Go2 的 MuJoCo 4 地形与感知仿真

使用 ROS 2 Humble、MuJoCo 4.1.0 和现有 ONNX 策略。仿真入口只加载
`legged_sim_hardware/SimSystemInterface`，通过 `/sim/low_state` 和 `/sim/low_cmd`
与独立仿真进程通信。原有 Unitree 入口、MuJoCo 3.3.6 和实机默认写入设置保持不变。

## 准备工作

以下命令在工作空间根目录运行，默认使用 Zsh。Bash 用户将 `.zsh` 改成 `.bash` 即可。先完成[基础依赖安装](installation.md)，包括 ONNX Runtime
和 Unitree 消息包。仿真器的编译依赖包括 `libyaml-cpp-dev`。
下载使用 `curl`，模型生成和一致性测试另需 `python3-numpy`、`python3-scipy`、`xacro`。

```zsh
source /opt/ros/humble/setup.zsh
src/legged_ros2/scripts/setup/mujoco4.sh
src/legged_ros2/scripts/setup/mujoco_models.py
colcon build --symlink-install
source install/local_setup.zsh
```

- 离线时为第一个脚本加 `--tarball /path/to/mujoco-4.1.0-linux-x86_64.tar.gz`，按主机选择架构。为第二个脚本加 `--offline /path/to/cache`，缓存下应有 `g1/meshes/` 和 `go2/assets/`。脚本会检查 SHA-256，拒绝覆盖哈希不同的本地文件。
- 默认使用仓库下的 `third_party/mujoco-4.1.0`。如用 `MUJOCO_VERSION` 安装其他 4.x，请在构建和测试前设置 `MUJOCO4_ROOT` 为对应安装根目录。若仅构建实机环境，可跳过以上两个安装脚本并给构建命令附加 `--cmake-args -DBUILD_MUJOCO_SIM=OFF`。恢复仿真时显式改回 `ON`。

## 安装图形界面

无头仿真可以跳过此步。最小 C++ 前端复用 [Studio 4.1.0](https://github.com/google-deepmind/mujoco/tree/4.1.0/studio) 的窗口、主题、相机和 Filament 渲染器。当前在 Linux X11 下使用 OpenGL。前端与 ROS 2 物理进程分开构建，运行时无需 Python Studio 环境。

首次构建需要 Git、curl、Ninja、CMake、支持 C++20 的编译器及标准库、X11/XRandR 和 OpenGL 开发文件。本机验证使用 CMake 3.31、Clang 18、libstdc++ 12 和 LLD。请先确认当前终端的 `cmake`、`CC`、`CXX` 指向可用工具链。下载和编译 Filament 等依赖需要数 GB 空间。

```zsh
src/legged_ros2/scripts/setup/mujoco_studio.sh
```

脚本在 `third_party/legged-studio-4.1.0/` 下缓存构建目录并安装程序和资源。修改 `sim/legged_mujoco_studio/` 后再运行同一个脚本即可增量编译。切换自旧版 Python 前端时，还需执行一次 `colcon build --symlink-install --packages-select legged_mujoco_sim` 并重新加载工作空间环境。仅修改前端无需重新编译 ROS 包。升级到交互控制面板版本时，本地通信格式和 ROS 消息均有变化，请重新构建 Studio 和整个 ROS 工作空间，再加载环境。

## 启动与控制

使用 Studio 只需一个终端。使用额外终端时也要加载相同的环境。使用独立的本机域，每个域只运行一台仿真机器人。

```zsh
source /opt/ros/humble/setup.zsh
source install/local_setup.zsh
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=195
```

### Studio 交互

```zsh
unset LIBGL_ALWAYS_SOFTWARE __GLX_VENDOR_LIBRARY_NAME
ros2 launch g1_description bringup_sim.launch.py
```

默认打开 Studio 和内置遥控。G1 进入综合场地，开启真值高程和位姿。Go2 将包名换成 `go2_description`，默认平地、关闭感知。两者都在初始姿态保持，运动控制器尚未激活。

1. **放置**。点击 **Place Robot** 后物理保持，遥控后端停用运动控制器。等待完成后，在地形上按住鼠标左键，拖出青色箭头指定朝向，松开确认。单击默认朝向 +X。右键或 Esc 取消选点，仍保持停用。模型需要浮动根关节、组 3 的足底碰撞球和组 0 地形。仿真器恢复初始关节角，沿各接触球竖直采样，取避免穿入地面所需的最大抬升量并留 2 mm 间隙。不会自动调节身体倾角或验证落脚稳定性。
2. **运行**。在 Robot 面板选择 G1 的 **Evolution** 或 **Amp**，Go2 选择 **Rl**。等到对应控制器显示 `active` 和 `RL ready` 再点 **Run**。按住 W/S 前后、A/D 横移、Q/E 转向，可组合按键。Linear 和 Angular 分别调整线速度与角速度档位，限值来自机型的 `keyboard_teleop.yaml`。
3. **目标**。Evolution 进入 `hold` 后点击 **Set Goal**，在地形上左键拖出橙色箭头并松开。空闲键盘保留固定目标，按方向键可接管，松开方向键保持当前位姿。**Stop** 取消目标并清空速度，保持策略运行。**Pause** 冻结物理积分，保留控制器。**Off** 停用运动控制器，建议先暂停。
4. **复位**。面板 **Reset** 先保持并确认运动控制器退出，再回到 MJCF 初始关键帧。重新选策略后再 Run。重新放置也需要重新激活策略。只测试地形时建议用真值。建图模式仍可使用，重置后应等待定位与高程重新就绪。建图时点选目标通过最近的世界根位姿和里程计根位姿做平面坐标转换，存在定位和采样误差。

窗口通过本地套接字收发数据。仿真 ROS 适配器发布 `/sim/control/input`，接收 `/sim/control/status`。独立的 `studio_teleop` 节点复用终端控制逻辑。Goal Manager 以 10 Hz 发布 `/goal_manager/status`，包含模式及平面目标。模式为 `inactive` 或 `waiting` 时目标无效。控制器继续通过 `/goal_reference` 接收目标。

### 外部遥控与命令行

如需单独运行键盘、手柄或直接发布速度，启动时关闭内置遥控。此时窗口仅负责物理操作，放置和复位前请自行保持并停用控制器。无图形环境传 `headless:=true`，会自动跳过 Studio 和内置遥控。

```zsh
ros2 launch g1_description bringup_sim.launch.py studio_teleop:=false scene:=flat
```

终端二确认广播器 active、运动控制器 inactive 后执行以下切换。以下命令以 G1 为例，Go2 的切换、诊断和复位命令都要将 `amp_controller` 换为 `rl_controller`。

```zsh
ros2 control list_controllers
ros2 control switch_controllers --activate amp_controller --strict
ros2 topic echo /amp_controller/diagnostics --once
```

确认 `safety_triggered: false` 后再解除保持。G1 的固定目标 PD 无法可靠维持自由平衡。
仅在静态控制器工作时解除保持可能导致摔倒。

```zsh
ros2 service call /sim/set_hold std_srvs/srv/SetBool "{data: false}"
ros2 topic pub -r 30 --times 180 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.30}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

使用 ROS 服务复位时先保持并停用策略。复位会清除仿真器内的指令，恢复 `policy_pose` 和配置中的吊绳开关。控制器内部的策略历史需要重新激活 RL 才能重置。复位后可重复上述切换步骤。

```zsh
ros2 service call /sim/set_hold std_srvs/srv/SetBool "{data: true}"
ros2 control switch_controllers --deactivate amp_controller --strict
ros2 service call /sim/reset std_srvs/srv/Trigger "{}"
```

- `headless:=false` 打开 Studio。传入 `headless:=true` 跳过图形进程。关闭 Studio 窗口或按 Esc 会结束本次仿真。
- 顶栏显示保持状态、仿真时间、吊绳和帧率。Run / Pause 或空格切换保持，Reset 或 Backspace 复位，B 切换弹性吊绳。保持期间冻结物理积分，控制器、状态发布和时钟仍运行。直接调用物理复位服务不会重置 RL 控制器历史。
- 左键拖动旋转，右键拖动平移，滚轮缩放，R 恢复默认视角。窗口与字号按主屏适配，`Ctrl + =` 和 `Ctrl + -` 调整字号。启动终端中请取消强制 Mesa 软件渲染。
- C++ 仿真器负责模型、控制、时钟和物理步进。启动时向前端传递一次已编译的机器人与场景，随后通过进程间套接字按帧同步。最小前端暂未提供鼠标拖拽施力、编辑、回放和完整侧栏。更换模型请修改配置后重新启动。
- 通过 `config_file:=/绝对路径/mujoco.yaml` 选用自定义配置。默认物理 1 kHz，状态 500 Hz，过期 100 ms 的命令清零。将 `sim.publish_clock` 改为 `true` 时，启动文件同步配置控制器、插件和状态发布器使用仿真时间。每个域只允许一个时钟源。
- `/sim/root_pose` 仅供观测。主 IMU 经 `/imu_state_broadcaster/imu` 输出，G1 另有 `/imu_in_torso/data`。

## 场景与感知

### 单项地形

G1 和 Go2 共用 `flat`、`stairs` 和 `lio`。传入 `scene:=场景名` 时，启动文件先查找当前机型的 `mjcf/scenes/arena_<场景名>.xml`，再查找公共包 `legged_mujoco_sim/scenes/`。下表中的路线由 G1 提供，机器人直接出现在路线起点，面向 +X。切换路线需要重新启动，复位会回到当前路线的起点。用 G1 测试水平踏石时，可在终端一运行下面的命令。先按上文设置两个终端的 ROS 环境。

```zsh
ros2 launch g1_description bringup_sim.launch.py studio_teleop:=false \
  scene:=stepping_stones_horizontal perception:=height_scan \
  show_height_scan:=true
```

等到启动完成、`evolution_controller` 已加载且 `/height_scan` 持续发布后，在终端二激活策略。等到诊断显示 `safety_triggered: false` 后，在 Studio 按空格运行物理仿真。

```zsh
ros2 control switch_controllers --activate evolution_controller --strict
ros2 topic echo /evolution_controller/diagnostics --once
```

再在终端二发送一次终点。水平踏石后半段略向右，持续直行容易偏离落脚点。目标使用 `odom` 坐标系，航向沿 +X。此例使用仿真真值，无需启动建图和 RViz。

```zsh
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  '{header: {stamp: now, frame_id: odom}, pose: {position: {x: 4.1376, y: -0.2725}, orientation: {w: 1.0}}}'
```

下表的终点仅适用于**单项场景**，单位为米。坑深从起点台面向下量。上下成对的路线在最高处共用一个平台，终点回到起点高度。同一次启动中也可按下文的键盘流程手动接管。

| `scene` | 路线 | 终点 (x, y) | 几何特征 |
|---|---|---|---|
| `stepping_stones_horizontal` | 水平踏石 | (4.138, −0.272) | 7 块踏石、4 块干扰石，坑深 2.011 m |
| `stepping_stones_random_height` | 错落踏石 | (4.022, 0.313) | 坑深 0.804 m |
| `stepping_stones_up_down` | 上下踏石 | (8.156, 0.078) | 中台高 0.667 m，坑深 1.297 m |
| `pallets_horizontal` | 近水平托盘 | (4.022, 0.313) | 坑深 1.494 m |
| `pallets_random_height` | 错落托盘 | (4.484, 0.393) | 坑深 0.412 m |
| `pallets_up_down` | 上下托盘 | (8.156, 0.078) | 中台高 0.667 m，坑深 1.402 m |
| `slope` | 上下坡 | (10.059, 0) | 中台高 0.633 m |
| `stairs_up_down` | 上下楼梯 | (9.864, 0) | 每级约 0.113 m，中台高 0.907 m |
| `rough` | 起伏地砖 | (5.009, 0) | 24 块倾斜地砖 |
| `platforms` | 独立平台 | 无固定终点 | 平台中心约 (1.566, 0.056)，高 0.167 m |

#### 场景几何

[地形组件](../robots/g1_description/mjcf/scenes/terrains/)为静态 MJCF，重复启动时几何布局保持一致。

- 踏石和托盘的尺寸、朝向和高度随路线变化。起点和终点各为 1 × 1 m，上下成对时中台也是 1 × 1 m。台面之间没有连续支撑，射线穿过空隙会命中坑底。
- 各路线的坑深固定。上下踏石从中台量到坑底约 1.964 m。
- 单项场景适合重复比较同一路线。稀疏场景的定位特征较少，建议先用 `perception:=height_scan`，雷达建图可用 `scene:=lio` 或综合训练场。

### 综合训练场

G1 省略 `scene` 或指定 `scene:=training` 会进入[综合训练场](../robots/g1_description/mjcf/scenes/arena_training.xml)。机器人出生在原点，面向 +X。默认开启真值高程和位姿，运动控制器初始未激活。Studio 中滚轮拉近，按 R 回到全景。

沿 4 m 宽的中央通道横移，面向 +X 或 −X 即可换路线。综合场与单项场景引用相同的路线文件，踏石和托盘各自保留对应的坑深。相邻路线和通道会出现在扫描边缘，比较策略输入时优先用单项场景。

| 从原点沿通道移动 | 朝前（+X） | 朝后（−X） |
|---|---|---|
| 原地 | 坡脚约在 x = 4.05 m，经过平台后下坡 | 平地直道，附近有墙、柱子和箱体供雷达定位 |
| 向左 | 3.8 m 处为上下楼梯，7.3 m 处为三级短台阶 | 青色踏石，3 m 处连续升降、5.5 m 处水平、8 m 处高低错落 |
| 向右 | 3.5 m 处是起伏地砖，7.5 m 处为独立平台 | 橙色托盘，3 m 处连续升降、5.5 m 处近水平、8 m 处高低错落 |

单独调试时仍可用 `scene:=flat`、`scene:=stairs` 或 `scene:=lio`。自定义场景可传 MJCF 文件路径或 `package://` URI 覆盖 `sim.arena_path`。命令行相对路径从当前目录解析，YAML 相对路径从配置文件所在目录解析。参考 [flat](../sim/legged_mujoco_sim/scenes/arena_flat.xml)，环境使用 `group="0"`，避免同名资源和重复地板。机器人由 `sim.mjcf_path` 加载。

### 感知模式

| `perception` | 仿真器输出 | 策略使用的高程 |
|---|---|---|
| `none` | 本体状态和 `/sim/root_pose` | 无 |
| `height_scan` | `/height_scan`、`/odom`、`/anchor_pose`、`/anchor_pose_propagated` 和可选 TF | 真值射线 |
| `lidar` | `/sim/lidar/points`、`/sim/lidar/imu` | 由建图链路提供 |
| `both` | 雷达数据及 `/sim/ground_truth/` 下的真值高程和位姿 | 由建图链路提供 |

未传 `perception` 时使用 YAML 中两个传感器各自的 `enabled`。雷达模式不发布真值 TF。只想输出真值位姿可在 YAML 中设置 `ros.publish_ground_truth: true`。不要在同一域中同时运行真值模式和外部建图节点。

### 高程可视化

在 Studio 顶栏勾选 **Height scan [H]** 或按 `H` 切换真值采样点。启动时加 `headless:=false perception:=height_scan show_height_scan:=true` 可直接显示。默认关闭，可在机型的 `config/sim/mujoco.yaml` 中修改 `studio.show_height_scan`，命令行设置优先。开关只在启用真值扫描的 `height_scan` 和 `both` 模式下出现。

- 采样点取自最近一次有效的 MuJoCo 射线与地形的交点。场景中的小球按世界坐标高度从青色过渡到橙色。G1 显示 33 × 21 个点，Go2 显示 17 × 11 个点。自定义大网格最多显示 1500 个点，策略输入保持完整。
- 在综合训练场全景中可用滚轮拉近观察。点位通过仿真器和 Studio 之间的本地套接字传输，只参与渲染。关闭显示或使用无头模式时不传输采样点。开关不影响扫描频率、物理接触和策略输入。
- 雷达建图仍可用 `perception:=lidar mapping:=true use_rviz:=true` 在 RViz 的 **Height samples** 查看 `/legged_elevation/debug_cloud`。改用 `perception:=both` 后可以同时在 Studio 查看真值点。此时策略使用建图结果，Studio 的点表示仿真真值。仅启用真值扫描时不会启动 RViz。

### G1 通过键盘使用 Evolution

G1 仿真和实机 RL 入口共用 [rl.yaml](../robots/g1_description/config/ros2_control/rl.yaml)，AMP 与 Evolution 同时加载，初始均为 inactive。AMP 无需高程输入。

以下示例使用独立的终端键盘。先在两个终端中加载上文的同一套 ROS 环境和域。下面两种方式任选一种。只用真值时无需 FAST-LIO 或 GPU 建图环境。

```zsh
ros2 launch g1_description bringup_sim.launch.py studio_teleop:=false \
  perception:=height_scan show_height_scan:=true
```

完整链路需要 [FAST-LIO 和高程建图依赖](zh/mapping/perception.md)。`mapping:=true` 会启动 FAST-LIO、里程计桥接、按机型配置的 IMU 传播和 GPU 高程图。可追加 `use_rviz:=true` 显示建图结果。此时不再单独启动雷达驱动、定位或高程节点。

```zsh
ros2 launch g1_description bringup_sim.launch.py studio_teleop:=false \
  perception:=both mapping:=true
```

在第二个终端中先等到有效高程连续发布数秒，再启动[键盘面板](zh/usage/keyboard-teleop.md)。`ros2 topic hz` 可用 Ctrl+C 结束。建图刚启动时出现少量无效格点过多的警告，通常需要等待地图覆盖足够的地面。

```zsh
ros2 topic hz /height_scan
ros2 launch g1_description keyboard_teleop.launch.py language:=zh
```

1. Studio 保持 `HELD`。在键盘终端按 `4` 激活 `evolution_controller`，确认面板显示已就绪。按 `3` 仍可选择平地 AMP。
2. 切到 Studio 按空格开始物理步进。回到键盘终端按住 `W` 前进。键盘空格清零速度，Studio 空格切换保持。
3. Evolution 激活后可点选目标或用键盘控制。非零速度接管目标，松键或速度断流 0.3 秒后锁定当前位姿。键盘终端按空格也可取消点选目标。**先停车、在 Studio 保持、在键盘按 0 停用控制器，再退出键盘**。详见[目标管理](zh/usage/keyboard-teleop.md#平面目标模式)。
4. 复位前也要先保持并停用控制器。按 Studio 的 Backspace 或调用 `/sim/reset`。仿真器丢弃未完成的点云并请求里程计重置。统一启动的建图链路会清除高程缓存并重启本次启动的 FAST-LIO 及 IMU 传播进程。等待新的位姿和高程稳定后再激活。保护锁存后也需要先停用再激活控制器。

**台阶测试** 使用 `stairs` 和真值高程时，G1 Evolution从初始位置接收 0.5 m/s 前进指令约 3.4 秒后清零，登上 30 cm 平台并站稳。另一次用 0.25 m/s 指令持续约 6.5 秒，机器人登上平台后从另一端走下。速度指令会先转换成跟随目标，实际速度有偏差。平台在 x = 3.4 m 处结束，注意提前停车。雷达建图行走测试在 `lio` 平直通道完成。

Go2 可用 `ros2 launch go2_description bringup_sim.launch.py studio_teleop:=false scene:=lio perception:=both mapping:=true`，键盘按 `3` 激活原策略。Go2 网格覆盖脚下区域，按当前外参静止时可能全部处于盲区。原策略无需高程，可沿通道向前走约 2 m 积累可见地面，再观察 `/height_scan` 和 `/legged_elevation/valid_ratio`。

### 传感器与时间

- 高度扫描沿躯干或机身的 yaw 对齐，复用 `config/perception/elevation.yaml` 中的采样几何。G1 为 33×21，Go2 为 17×11。按 `y * size_x + x` 写入锚点高度减地面高度，缺少地面命中时丢弃该帧。策略独立减去 `height_offset`。
- `config/sensors/sim.yaml` 定义点云和雷达 IMU 的话题与字段。仿真器从 `lidar_extrinsics_file` 读取安装位姿、雷达 IMU 到点云的变换及加速度单位，统一启动时 FAST-LIO 同步读取该变换。雷达 IMU 在安装点计算比力，静止时模长约 1 g。
- 默认 10 Hz、每帧 20 片、每片 1000 条射线。每片按实际采样位姿计算，IMU 与分片同频，默认 200 Hz。点云时间戳为帧起点，`time` 为相对纳秒数，同片共享时间。点数随有效命中变化。为等待 TF，整帧在最后一次有效命中后至少 15 ms 发布，测量时间保持不变。
- `mid360` 使用近似花瓣轨迹和固定强度，未复刻厂商发射序列、噪声、反射率或机身遮挡。另支持 `spinning`。射线工作线程使用独立的 MuJoCo 数据和有界队列，过载时丢弃不完整扫描。
- `both` 下可按 `header.stamp` 对齐 `/sim/ground_truth/height_scan` 和 `/height_scan`，按 `measurement_stamp` 检查地图年龄。比较的是同一时刻策略看到的局部网格。真值位姿在 world，估计位姿在初始化的 odom，比较轨迹前应先对齐坐标系。
- 分终端调试可省略 `mapping:=true`，另起 `localization.launch.py sensors:=sim single_threaded:=true` 和 `elevation.launch.py single_threaded:=true`。若启用 `sim.publish_clock`，两个独立入口都需追加 `use_sim_time:=true`。分开启动时，仿真复位后自行重启独立的 FAST-LIO。统一入口自动同步时钟并管理估计器重启。

### 独立构建核心

`legged_mujoco_core` 只使用 C++、MuJoCo、YAML-CPP 和线程库。消息转换、话题和时间调度位于 `src/ros/`，Studio 进程通信位于 `src/studio/`。在工作空间根目录直接执行以下命令，测试需要 GTest。

```zsh
cmake -S src/legged_ros2/sim/legged_mujoco_sim -B /tmp/legged-core -DWITH_ROS=OFF
cmake --build /tmp/legged-core -j4
ctest --test-dir /tmp/legged-core --output-on-failure
```

独立调用时使用普通文件路径，或传入自己的包路径解析函数。只构建库可追加 `-DBUILD_TESTING=OFF`。

## 模型维护

[G1 Rev 1.0 和 Go2 专用生成器](../tools/unitree_mjcf/generate_mjcf.py)固定宇树官方 XML 的提交和 SHA-256，按本地展开的 URDF/Xacro 重建运动链、合并固定链接惯量、设置碰撞和关节限位，按策略的关节名设置初态。每个受控关节绑定一个单位传动比的力矩电机。IMU 需要同一 site 的姿态、角速度和加速度传感器。网格清单和许可证位于各机型的 `mjcf/` 下。

| 机型 | 官方基准 | 本地选择 |
| --- | --- | --- |
| G1 | [29 DOF Rev 1.0](https://github.com/unitreerobotics/unitree_ros/blob/42af0795621533717003885bdcbe1c88266a1ce4/robots/g1_description/g1_29dof_rev_1_0.xml) | 33.34114202 kg，固定橡胶手，踝关节及腰 roll/pitch 35 N·m |
| Go2 | [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco/blob/1a37b051a10be723405b7ed6dc839361af036d88/unitree_robots/go2/go2.xml) | 16.166 kg，小腿 35.55 N·m，后腿大腿范围 [-1.5708, 3.4907] rad |

G1 的实机手型尚未确认。两台机器人的 `armature=0.01` 是仿真假设，未做实机参数辨识。当前实施位置与力矩限位，未额外执行 URDF 速度限幅。

修改 Xacro 或策略默认姿态后，在已加载工作空间的环境中按需重新生成对应机器人并复测。离线时为生成命令加 `--source /path/to/official.xml`。日常运行直接加载已生成的 `robot.xml`。

```zsh
src/legged_ros2/tools/unitree_mjcf/generate_mjcf.py g1
src/legged_ros2/tools/unitree_mjcf/generate_mjcf.py go2
colcon build --symlink-install
source install/local_setup.zsh
python3 -m pytest -q src/legged_ros2/test/test_mujoco_models.py
```

一致性测试通过独立的 C++ 探针读取 MuJoCo 编译结果，每台机器人对照 102 组姿态，包括刚体、IMU、足底和总质心，并校验限位与启动插件选择。
