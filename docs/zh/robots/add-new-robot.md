# 新增机器人

1. 在 `robots/` 下创建 description 包，安装 Xacro、网格、配置和 launch 文件。
2. 在 `hardware/` 下实现厂商插件，继承 `legged::LeggedSystemInterface`，用 pluginlib 导出为 `hardware_interface::SystemInterface`。厂商协议、关节编号、校验和与手柄解码放在此处。
3. 每个关节声明 position、velocity、effort、kp、kd 命令，以及 position、velocity、effort、position_des、velocity_des 状态。检查力矩上下限、关节名覆盖和 IMU 名称。
4. 用官方控制器管理器先加载广播器和静态控制器，保持低层写入关闭。遥控桥按 [Joy 索引约定](../../../core/legged_ros2_control/include/legged_ros2_control/joy_mapping.hpp) 发布消息。
5. 根据[策略配置说明](../rl/customization.md)接入模型，验证输入输出、状态超时和停用后的命令。
