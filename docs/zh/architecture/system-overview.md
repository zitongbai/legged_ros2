# 系统架构

两个机器人共用 [bringup.launch.py](../../../hardware/legged_unitree_hardware/launch/bringup.launch.py)。官方 `controller_manager/ros2_control_node` 执行 `read → update → write`。默认只读，广播器自动激活，静态控制器和 RL 控制器以 inactive 状态加载。

| 目录 | 职责 |
| --- | --- |
| `core/legged_msgs` | 高程输入与诊断消息 |
| `core/legged_ros2_control` | 关节和 IMU 接口、公共校验、标准 Joy 遥控 |
| `core/legged_ros2_controller` | 接口绑定与释放、静态姿态控制 |
| `core/legged_rl_controller` | 独立 C++ 策略库与 ROS 2 控制器插件 |
| `hardware/legged_unitree_hardware` | Go2 和 G1 消息、关节编号、CRC 和手柄桥接 |
| `robots/legged_description` | G1 和 Go2 共用的 [雷达安装模板](../../../robots/legged_description/urdf/lidar.xacro) |
| `robots/{g1,go2}_description` | 各机型的 Xacro、启动文件、标定外参、控制配置和策略 |
| `perception/legged_mapping` | FAST-LIO、重力与足底初始化、机身里程计和锚点姿态 |
| `perception/legged_elevation` | [GPU 滚动地图和高程采样](../mapping/perception.md) |
| `tools/legged_calibration` | 双 IMU 离线六自由度外参标定，兼容点云里程计旋转标定 |

两款机器人的主 Xacro 都通过 `$(find legged_description)/urdf/lidar.xacro` 引入模板。模板读取 `lidar_extrinsics_file` 指定的外参，默认使用各机型包内的 `config/calibration/lidar_extrinsics.yaml`。

## 每个控制周期

1. Unitree 接收线程记录 LowState 到达时刻。硬件层读取最新快照，检查状态和 IMU，默认超过 0.1 秒未收到有效状态就禁止写出。
2. 控制器按策略关节顺序读取状态，从实时缓冲取得需要的外部输入，调用 `Policy::step`。
3. 策略内核检查有效期，采样离线轨迹，组装张量，同步执行 ONNX 推理并映射关节目标。控制器写命令并尝试发布诊断。
4. 硬件层检查命令有限性，按 URDF 限制前馈力矩。仅在允许写入且状态健康时发布命令。

`/joy` 经通用遥控节点转换为 `/cmd_vel` 和控制器切换请求。手柄按键和速度缩放在各机器人的 `config/joystick_teleop.yaml`。[键盘面板](../usage/keyboard-teleop.md) 根据启动参数 `g1` 或 `go2` 加载对应的 `config/keyboard_teleop.yaml`。详见[策略配置](../rl/customization.md)。
