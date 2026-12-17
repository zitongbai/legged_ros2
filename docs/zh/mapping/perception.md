# MID-360 定位、高程图与离线标定

## 准备环境

从工作区根目录运行，先按安装指南构建主控。定位依赖需要 vcstool、CMake、PCL 和 ROS 2 Humble。高程图需要系统 Python 3.10、uv 或系统 pip，以及支持 CUDA 12 的 NVIDIA 驱动。

```bash
cd ~/deploy_ws
source /opt/ros/humble/setup.bash
source ~/repos/unitree_ros2/cyclonedds_ws/install/setup.bash
src/legged_ros2/scripts/setup/perception.sh
src/legged_ros2/scripts/setup/elevation_venv.sh
```

`scripts/setup/perception.sh` 只从 `deps.repos` 选取 Livox-SDK2、livox_ros_driver2 和 FAST_LIO，拉取源码到 `src/legged_ros2/third_party/`。已有的源码目录会复用，请确认版本一致。脚本从工作区根目录构建，产物路径如下。

| 依赖 | 构建目录 | 安装目录 |
| --- | --- | --- |
| Livox-SDK2 | `build/livox-sdk/` | `install/livox_sdk/` |
| Livox ROS 2 驱动 | `build/livox_ros_driver2/` | `install/livox_ros_driver2/` |
| FAST-LIO | `build/fast_lio/` | `install/fast_lio/` |

驱动直接链接工作区内的 SDK。普通 `colcon build` 会跳过 `third_party/`，清理工作区或更新定位依赖后请重新运行 `scripts/setup/perception.sh`。

高程图使用工作区根目录下的 `.venv_elevation`。可在安装前设置 `LEGGED_ELEVATION_VENV`，启动时也可传 `venv_path:=绝对路径`。无需激活 venv。只有高程图进程会加载它。x86_64 使用锁定的 CUDA 12 运行库和 NVRTC，aarch64 使用 JetPack 的 CUDA 12。安装脚本最后会执行 GPU 融合、滚动、清图测试。

## 定位与采样

在每个终端加载下列环境。确认驱动、关节状态和 FAST-LIO 使用同一主机时间基准。

```bash
cd ~/deploy_ws
source /opt/ros/humble/setup.bash
source ~/repos/unitree_ros2/cyclonedds_ws/install/setup.bash
source install/local_setup.bash
```

### 选择数据源

传感器启动与定位分开。每个终端都要加载上面的环境。真机使用与机器人匹配的 DDS 网卡和域。以下命令从工作区根目录执行。

**G1 默认启动本机 Livox 驱动。启动前请先[手动关闭原厂雷达服务](#g1-手动切换雷达服务)，确认原厂话题停止。** 若保留原厂驱动，传感器和定位两个入口都要指定 `sensors:=unitree`。

| 数据源 | 传感器启动命令 | 定位命令 | 标定配置 |
|---|---|---|---|
| G1 本机 Livox，默认 | `ros2 launch g1_description sensors.launch.py` | `ros2 launch g1_description localization.launch.py` | `g1_description/config/sensors/livox.yaml` |
| G1 原厂 | `ros2 launch g1_description sensors.launch.py sensors:=unitree` | `ros2 launch g1_description localization.launch.py sensors:=unitree` | `g1_description/config/sensors/unitree.yaml` |
| Go2 外接 Livox | `ros2 launch go2_description sensors.launch.py` | `ros2 launch go2_description localization.launch.py` | `go2_description/config/sensors/livox.yaml` |

G1 的两种 `sensors.launch.py` 模式都会启动躯干 IMU 转换节点，勿重复运行。原厂模式要求机载 `lidar_driver` 已运行。Go2 的参考 IMU 由 `imu_state_broadcaster` 提供。仅回放已有话题时跳过传感器启动。

只想启动本机雷达可用 `ros2 launch g1_description lidar.launch.py` 或 `ros2 launch go2_description lidar.launch.py`。此入口不会启动躯干转换、定位或高程图。它和上表中启动本机 Livox 的命令二选一。启动本机驱动前核对 `config/sensors/MID360_config.json`，G1 雷达为 `.120`，Go2 为 `.20`，示例接收端均为 `192.168.123.200`。可在传感器或独立雷达命令上加 `mid360_config:=/绝对路径/MID360_config.json` 覆盖。保持驱动外参全零。

### G1 手动切换雷达服务

对同一台雷达只运行一个主驱动。所有 launch 和标定工具均不切换原厂服务或运控模式。切换数据源前停止依赖当前话题的定位、标定、导航和策略，确认目标 ROS 域中仅一台机器人。加载工作区环境后可在任意目录查询服务。

```bash
ros2 run legged_unitree_hardware unitree_lidar status
```

仅计划改用本机 Livox 时执行 `ros2 run legged_unitree_hardware unitree_lidar disable`。确认原厂雷达话题停止后再启动本机驱动。恢复时先停止本机驱动，确认进程退出，然后执行 `ros2 run legged_unitree_hardware unitree_lidar enable`。检查 `/utlidar/imu_livox_mid360` 和 `/utlidar/cloud_livox_mid360` 恢复。`legged_unitree_hardware` 包中的工具通过 Unitree ROS 2 RobotState 接口查询并核对 `lidar_driver` 状态，服务开启不保证传感器已出数。

旧版构建在退出时可能报 `free(): invalid pointer`。重新运行 `src/legged_ros2/scripts/setup/perception.sh`，让 SDK 内置的日志库与 ROS 2 的系统 spdlog 隔离。已在断网、无雷达数据的环境验证正常退出，带数据退出仍需真机复测。

实机记录中还发现局部逐点时间倒序。FAST-LIO 去畸变前会排序，扫描结束时间仍取自过滤后末点。当前保留原始逐点时间，动态去畸变需单独验证。

### 启动定位

按上表准备话题，在不同终端运行。已有主控发布关节状态和机器人 TF 时跳过第一行。

```bash
ros2 launch g1_description bringup_broadcasters.launch.py
ros2 launch g1_description localization.launch.py use_rviz:=true
ros2 launch g1_description elevation.launch.py publish_debug_cloud:=true
```

Go2 将包名替换为 `go2_description`。广播入口固定只读，传入 `enable_lowlevel_write:=true` 会拒绝启动。定位启动 FAST-LIO 和 `robot_odom_bridge_node`，高程图消费 `/cloud_registered_body`。两者均不会启动驱动。机型入口默认读取各自 `config/perception/` 下的 YAML，可用 `config_file:=/绝对路径/文件.yaml` 覆盖。

两个入口的 `use_rviz` 均默认关闭。建议按任务选择一个窗口，可用 `rviz_config:=/绝对路径/视图.rviz` 覆盖。

- 定位用 `rviz2/localization.rviz`。G1 默认以 `odom` 为固定帧，启动状态广播并等待自动初始化完成后，机器人模型和点云会一起显示。初始化前若只看雷达，可临时将固定帧切到 `camera_init`。Go2 仍默认使用 `camera_init`。
- 高程用 `ros2 launch g1_description elevation.launch.py use_rviz:=true`，加载 `rviz2/elevation.rviz`。固定帧为 `odom`，自动开启调试点云，可显式传 `publish_debug_cloud:=false` 关闭。等待地面初始化后检查采样点与原始场景的重合情况。

机型包通过 [共享启动代码](../../../robots/legged_description/legged_description/bringup.py) 传入文件路径。直接调用通用 `legged_mapping` 定位入口时必须提供 `config_file` 和 `sensors` 两个文件路径，通用 `legged_elevation` 入口只要求 `config_file`。通用入口不再解析 `robot`。

- `config/launch.yaml` 中的 `sensors` 是传感器与定位共用的默认值。机型定位入口通过 `sensors:=名称` 读取本机型的 `config/sensors/名称.yaml`，也可传入绝对文件路径回放。FAST-LIO 和桥接节点使用同一份 `lidar.imu_topic`。
- `localization.yaml` 维护根与锚点坐标系、足底接触点、初始化方式和 `fast_lio_config`。
- 本机 Livox 点云与 Xacro 共用 `config/calibration/lidar_extrinsics.yaml` 的 `lidar_cloud_frame`。如需替换外参，给传感器和广播入口传入相同的 `lidar_extrinsics_file`。驱动仍将 IMU 消息标记为 `livox_frame`。
- 传感器 YAML 描述 `robot_imu.topic`、`robot_imu.frame_id` 及 `lidar` 的 `cloud_topic`、`imu_topic`、`cloud_format`、`point_time_unit`、`scan_lines`、`scan_rate`。原厂 `pointcloud2_xyzir_time` 选 FAST-LIO 类型 2，要求 float32 的 x、y、z、intensity、time 和 uint16 的 ring。逐点时间相对帧起点，支持 s、ms、us、ns。Livox `livox_custom` 选类型 1，偏移量单位固定为 ns。两款机器人均使用 4 线、10 Hz，关闭特征提取。
- `fast_lio_config` 支持绝对路径和文件名，优先在定位配置同目录查找，再查 FAST-LIO 的 config 目录。G1 选用 `fast_lio.yaml`，Go2 选用 `mid360.yaml`。换雷达时同时核对内部外参。可用 `preprocess_blind` 覆盖最小距离，默认 0.5 米。`auto_init_on_startup:=auto` 使用机型默认值。
- `elevation.yaml` 使用 ROS 参数格式，必填 `frame_id` 和 `body_frame`。通过 `sensor_frame`、`accepted_cloud_frames`、`cloud_topic`、`output_topic` 和 `odom_frame` 对接数据源。地图参数为 `map_resolution`、`map_length` 和 `enable_visibility_cleanup`。

G1 和 Go2 默认自动初始化。启动定位前确保 RL 未激活、机器人静止站立且足底接地。桥接节点检查 IMU 静止状态，无法判断足底是否实际接地。悬挂调试时请传入 `auto_init_on_startup:=false`。

仅在关闭自动初始化或需要重设原点时，才在静止落地、RL 未激活的条件下调用下方服务。请求受理后等待第一条 `/odom`。

```bash
ros2 service call /robot_odom_bridge/reset_odom std_srvs/srv/Trigger '{}'
ros2 topic echo --once /anchor_pose
ros2 topic hz /height_scan
```

在 RViz2 设固定帧为 `odom`，比较 `/cloud_registered` 和 `/legged_elevation/debug_cloud`。平地最低足底应接近零，G1 站立躯干高度约 0.83 m。检查转腰时根节点位置与速度。单独清图可调用 `/legged_elevation/clear_map`。

G1 由传播位姿触发采样，Go2 由点云触发。G1 配置为 21×33，Go2 配置为 11×17。仅使用平地输入的策略不会消费这些数据。通过 `config_file:=/绝对路径/参数.yaml` 修改采样参数，G1 默认采用下方 Evolution 窗口，沿躯干朝向前移 1 米，纵向覆盖 −0.6 至 2.6 米。AMP Perceptive 使用 `[0.0, 0.0]`。感知配置和策略的 `center_offset_xy` 必须一致。Evolution 的目标输入见[平面目标观测](../rl/customization.md#平面目标观测)。

```yaml
legged_elevation:
  ros__parameters:
    frame_id: torso_link
    body_frame: torso_link
    alignment: yaw
    size_xy: [3.2, 2.0]
    center_offset_xy: [1.0, 0.0]
    resolution: 0.1
    max_invalid_ratio: 0.30
```

用 `ros2 topic echo /legged_elevation/valid_ratio` 查看采样窗口中已观测且高度有限的格点比例（`std_msgs/msg/Float32`，0 到 1）。每次计算覆盖率都会发布，低于 70% 时仍发布比例，但不发布该帧高度和调试点云。若因 TF 缺失等原因未进入采样，则没有新比例。

按机型配置 `body_boxes`，在 `body_frame` 下每六个连续浮点数表示一个包围盒的最小 XYZ 和最大 XYZ。未配置包围盒或填写空数组时只过滤非有限点。即使补全后的高度均为有限数，窗口内未观测或无效的格点占比超过 `max_invalid_ratio` 仍会拒发该帧。

## G1 高频位姿与开环录包

`deps.repos` 固定 FAST_LIO Fork 的提交。升级旧工作区时，先移除或更新旧的 `third_party/FAST_LIO`，再运行 `bash src/legged_ros2/scripts/setup/perception.sh`、构建机器人描述包并重新加载环境。

| 话题 | 典型频率 | 用途 |
| --- | --- | --- |
| `/fast_lio/state` | 10 Hz | 扫描末校正状态、重力、偏置与加速度比例，可靠传输 |
| `/fast_lio/imu_odometry` | 200 Hz | 独立进程从校正时刻重算缓存 IMU，后续每条新 IMU 推进一次 |
| `/anchor_pose_propagated` | 最高 200 Hz | 桥接节点缓存刚性外参，直接计算 odom 中的躯干位姿，不新增 TF |
| `/height_scan` | 目标 100 Hz | 使用最新 CPU 地图快照按位姿重采样，GPU 仍按点云融合 |
| `/legged_elevation/debug_cloud` | 最高 10 Hz | 仅调试时启用 |

三个高频话题均使用 best effort，深度 1。原有 `/odom`、`/anchor_pose` 和动态 TF 保持校正频率。重置时停止发布躯干位姿，重新初始化后恢复。只对锚点与雷达 IMU 刚性连接的机型启用传播。两节点共用固定时间偏移，禁止动态时间同步。默认校正外推上限 250 ms，IMU 断档超过 30 ms 等待新的有效校正。回放时间回退时重启节点。

`header.stamp` 是位姿时间，`measurement_stamp` 保留点云时间。前者早于后者或相差超过 250 ms 时跳过。策略仍以点云时间判断地图新鲜度。比较采样频率可给高程启动命令传 `max_sample_rate_hz:=200.0`。恢复旧流程时定位传 `enable_imu_propagation:=false`，高程同时传 `sampling_mode:=on_scan`。仅关闭传播会让默认高程节点一直等位姿。

### 开环录包

使用 G1 本机 Livox 配置，按上文启动传感器、只读广播、定位、高程。每个终端先加载真机环境。开始录制后保留静止段和动态段，避免中途重置。Ctrl+C 结束后等写盘完成。

```zsh
cd ~/deploy_ws
source src/legged_ros2/scripts/real/env_unitree.sh
bash src/legged_ros2/scripts/real/record_open_loop.sh
```

脚本只订阅 18 个话题，`--topics` 可列出清单。批次目录为 `work_dirs/open_loop/g1/<时间>/`，含 SQLite 录包 `bag/`、安装目录下的默认 YAML/JSON 快照、版本和工作区状态。额外的 launch 覆盖值需单独记录。

## 标定

标定只需两路 IMU。先按上表启动对应传感器，G1 固定头部角度后保持两路 IMU 刚性连接。无需启动定位或 GPU 节点。

G1 默认外参来自固定低头安装下的实机标定（批次 `20261214_234915_173663`，`full` 模式）。更换机体、调整头部角度或移动雷达后，应重新标定 `mount_to_lidar_imu`，保留 `lidar_imu_to_cloud` 和固定 Xacro 链。以下命令将当前外参用作 `--cad` 参考，因此页面的“相对 CAD”表示相对这次实测值的变化。

```bash
cd ~/deploy_ws
tools=src/legged_ros2/tools/legged_calibration
config=src/legged_ros2/robots/g1_description/config
cad="$config/calibration/lidar_extrinsics.yaml"
sensors="$config/sensors/livox.yaml"
python3 "$tools/web_tool.py" --cad "$cad" --sensors "$sensors"
```

使用 G1 原厂驱动时将标定配置换成 `config/sensors/unitree.yaml`。本机 Livox 便于对照本机时间，但接收时间与真实采样时间仍有差异。更换驱动时复核轴向、单位与时钟漂移，勿把两台主机间的时间差直接填入 FAST-LIO 雷达和内部 IMU 的时间补偿。

`recorder.py` 与 `web_tool.py` 共用 `--sensors`，校验 `robot_imu.frame_id` 与 `reference_imu_frame`。命令行 `--robot-imu`、`--lidar-imu` 或 `--odom` 优先。省略配置时仍默认订阅 `/<reference_imu_frame>/data` 和 `/livox/imu`。使用 Go2 时改用 Go2 的 CAD 与传感器文件。

实时标定默认把两份文件放在工作区根目录下的同一个批次目录中。路径与启动命令所在目录无关，结束采集后页面会显示原始数据的绝对路径，可直接复制。

```text
work_dirs/calibration/<机型>/<年月日_时分秒_微秒>/
├── recording.npz          # 点击“结束采集并求解”时保存
└── lidar_extrinsics.yaml  # 点击“确认写入 YAML”后保存
```

机型取自 `--cad` 路径中的 `<机型>_description`，独立模板使用去掉扩展名的文件名。每次点击“开始采集”或“新一轮采集”分配一个新批次，写文件时自动创建目录。`--record` 和 `--output` 可以分别指定其他路径。Web 回放保留原输入，不重复录制，确认后将结果保存到新批次。

### 选择模式

| 模式 | 输入及约束 | 写入 `mount_to_lidar_imu` |
| --- | --- | --- |
| `cad_prior`（默认） | 双 IMU，平移使用 CAD 软约束。先验标准差默认 0.02 m | XYZ 和 RPY，激励不足的方向可能主要由先验决定 |
| `full` | 双 IMU，自由求解。平移不可观或预测不确定度过大时拒绝输出 | XYZ 和 RPY |
| `rotation_only` | 两路角速度，兼容旧 NPZ 和 `--odom` | 仅 RPY，保留原 XYZ |

### 采集和验收

1. 打开终端显示的本地网址，核对两个输入和坐标系。静止时确认两路加速度模长分别接近 9.81 m/s² 或 1 g。检查 YAML 中的 `robot_acc_unit`、`lidar_acc_unit`，可用 `--robot-acc-unit`、`--lidar-acc-unit` 覆盖采集或回放单位。新 NPZ 保留原始数值和单位，回放优先使用显式参数、录制单位、CAD 配置，缺省为 `m_s2`。六自由度求解按 1 g = 9.80665 m/s² 换算，任一路模长中位数超出 7–13 m/s² 时拒绝求解。
2. 网页默认待机，双路在线后点击“开始采集”，确认状态变为“采集中”且计时、帧数递增。保持两个传感器相对位置固定，观察横滚、俯仰、偏航三轴的提示。出现绿色“建议结束采集”时即可结束，无需等三条全满。
3. 点击“结束采集并求解”，先保存 NPZ 再求解。失败时可换模式重算。页面显示开始和结束时间、位置（mm）、姿态（°）、时间偏移（ms）以及相对 CAD 的变化。完整 JSON 可展开查看。检查三轴角速度和补偿后的比力曲线、`rms_rad_s`、`acc_rms_m_s2`、`cad_difference_deg` 与 `cad_translation_diff_mm`（安装系逐轴差及总距离）。报告中 `t_robot = t_lidar + dt_s`。G1 采用接收时间，还应检查采样抖动。
4. `translation_std_mm` 是消除常值加速度零偏后、按 0.30 m/s² 标称噪声预测的参考 IMU 系三轴标准差，不能替代实测误差。`null` 表示该方向不可观。`full` 要求最小特征值至少为 10 且三轴标准差均不超过 25 mm。若出现激励不足提示，优先重新采集。用独立录制重复验证，再点击“确认写入 YAML”。试用结果时，将网页显示的 YAML 绝对路径传给启动参数 `lidar_extrinsics_file`。

### 如何看采集提示

网页使用和求解器相同的双路重叠区间和滤波方式，去除平均角速度后分别累计各轴能量。每条以 1.0 rad²/s 为固定参考值。两路角速度各自的第二主方向能量也需达到该参考值，避免把沿同一斜轴的旋转误认为多个独立方向。这个数值只影响网页建议，不会阻止提前保存或更改求解器阈值。

仅旋转模式只检查旋转激励。六自由度和 CAD 软约束模式还检查加速度单位与平移可观性。X 向位置不确定时，绕 Y、Z 的变速旋转有助于估计 X 向杆臂。若信号中断，先检查两路输入。建议达标后仍需查看求解报告并复核重复性。

### 录制和回放

Web 和采集脚本都接受 `--input 录包目录` 或 `--input /路径/recording.npz`。单独运行采集脚本时，终端会打印录制文件的绝对路径。以下以 G1 为例，将 `recording` 设为本次打印的路径。

```bash
cad=src/legged_ros2/robots/g1_description/config/calibration/lidar_extrinsics.yaml
sensors=src/legged_ros2/robots/g1_description/config/sensors/livox.yaml
python3 "$tools/recorder.py" --cad "$cad" --sensors "$sensors" --seconds 30
recording="$PWD/work_dirs/calibration/g1/<批次目录>/recording.npz"
python3 "$tools/solver.py" "$recording" --cad "$cad" --mode cad_prior \
  --cad-prior-sigma 0.02 --output "$(dirname "$recording")/lidar_extrinsics.yaml"
python3 "$tools/solver.py" "$recording" --cad "$cad" --mode full
```

命令行求解省略 `--output` 时只打印报告。旧版仅含角速度的 NPZ 应显式指定 `--mode rotation_only`。仅有点云里程计时，采集端用 `--odom /Odometry` 代替雷达 IMU。若里程计姿态对应点云坐标系，再加 `--odom-child lidar_cloud`，求解时去除 `lidar_imu_to_cloud` 的固定旋转。

### 坐标约定

`mount_frame` 必填。`reference_imu_frame` 与机身 IMU 的 `header.frame_id` 一致。`mount_to_reference_imu` 给出参考 IMU 在挂载系中的 XYZ（米）和 RPY（弧度），省略时视为单位变换。双 IMU 求解的是参考 IMU 到雷达 IMU 的相对外参，写回前左乘 `mount_to_reference_imu`。雷达内部的 `lidar_imu_to_cloud` 保持原值。

Go2 启动和可视化时均由 [robot.xacro](../../../robots/go2_description/urdf/robot.xacro) 生成 URDF。`base` 与 `trunk` 重合，`imu_link` 相对 `base` 的设计偏移为 `[-0.02557, 0, 0.04232]` m，RPY 均为零。广播器发布的参考帧为 `imu_link`。离线标定读取 YAML 中的 `mount_to_reference_imu`，测试会核对它与展开后的 Xacro 一致。使用不同硬件版本时，请先核对参考 IMU 的实际安装位置。
