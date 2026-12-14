# 项目概览

`legged_ros2` 的目标是把腿式机器人的硬件通信、`ros2_control` 控制器、机器人描述、RL policy 推理和外部感知辅助工具组织成一套可复用的 ROS 2 栈。

这个仓库不是单一 demo。它更像是一套可扩展框架：底层通过硬件接口连接真实机器人或仿真器，中间通过 `controller_manager` 管理控制器，上层通过 launch 和 YAML 组合不同运行模式。

## 核心能力

- 通过 `ros2_control` 暴露关节和 IMU 接口。
- 支持 Unitree Go2 和 G1 的硬件接口插件。
- 提供静态姿态控制、RL 控制等 controller 插件。
- 支持加载 Isaac Lab 导出的 ONNX policy 和 `policy.yaml`。
- 提供 Go2/G1 的机器人描述、控制器配置和 bringup launch。
- 支持按机型加载[定位、高程采样与标定配置](../mapping/perception.md)。

## 运行环境

当前文档以以下环境为基准：

- Ubuntu 22.04
- ROS 2 Humble
- `ros2_control`
- Unitree ROS 2 / Unitree SDK 相关消息和通信环境
- ONNX Runtime 1.22.0

## 主要包职责

官方控制器管理器驱动控制循环。`core/` 提供共享消息、硬件基类、通用遥控、静态控制和同步策略推理。`hardware/` 包含 Unitree 的硬件插件和遥控桥。`robots/` 提供两套机器人描述及配置。`perception/` 提供定位和高程图采样。详见[系统架构](../architecture/system-overview.md)。

## 推荐先跑通的路径

对新用户，推荐先用 Go2 跑通下面路径：

1. 安装 ROS 2 Humble、Unitree ROS 2 和本仓库依赖。
2. 下载 ONNX Runtime 到 `third_party/`。
3. 构建 workspace。
4. 在 Unitree Mujoco 中运行 Go2 仿真。
5. 启动 `go2_description bringup_rl.launch.py`。
6. 通过手柄切换站立、坐下和 RL 控制器。

实机运行需要额外确认网络、DDS、低层控制服务和安全空间，不能直接照搬仿真流程。
