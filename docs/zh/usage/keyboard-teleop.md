# G1 和 Go2 键盘遥控

`legged_keyboard_teleop` 在一个终端里切换运动控制器、发送速度并显示 RL 诊断。启动时指定已安装的机器人配置（例如 `g1` 或 `go2`），省略或填错会提示用法并退出。工具从 `<robot>_description/config/keyboard_teleop.yaml` 发现可用配置。新描述包可加入 `legged_keyboard_profiles` 包组，随键盘工具一起构建。它通过 ROS 2 控制器管理器和 `cmd_vel` 工作，不直接写电机指令。

## 在仿真中启动

先完成 [Unitree Sim2Sim 安装](../../../third_party/README.md#unitree-sim2sim)。如果刚更新了工作区，在工作区根目录加载平时使用的 ROS 环境，然后运行 `colcon build --symlink-install --packages-up-to legged_keyboard_teleop`。

下面三个 Bash 或 Zsh 终端都从仓库根目录启动。仅在确认隔离的本机仿真域中启用低层写入。仿真器默认使用域 1 和回环接口 `lo`。如果已设置 `ROS_DOMAIN_ID`，请确保它和仿真器一致。

**终端 1** 启动一台仿真机器人。Go2 使用 `./scripts/run_unitree_sim.sh go2`，G1 使用以下命令。

```bash
./scripts/run_unitree_sim.sh g1 --elastic-band
```

**终端 2** 启动对应的控制栈。Go2 将下方的 `g1_description` 替换为 `go2_description`。关闭手柄遥控，避免多个节点同时发布速度。

```bash
source scripts/env_unitree_sim.sh
ros2 launch g1_description bringup_rl.launch.py enable_lowlevel_write:=true enable_teleop:=false
```

**终端 3** 在下列两条命令中选择与控制栈对应的一条。机型参数只用于选择本地配置，通信目标由 ROS 域和命名空间决定。需要交互式终端，建议至少 55 列、17 行。

```bash
source scripts/env_unitree_sim.sh
ros2 run legged_keyboard_teleop keyboard_teleop g1
# Go2 使用下面这条
# ros2 run legged_keyboard_teleop keyboard_teleop go2
```

1. 面板显示机型和关节频率后，在终端 3 按 `1`，等约 5 秒完成站立轨迹。
2. **G1** 在 MuJoCo 窗口逐次按 `8` 放长弹力带，直到双脚着地，保留部分支撑。默认场景实测约 6 次。Go2 跳过此步。
3. 回到终端 3 按 `3`。看到 `rl_controller` 和 `RL ready` 后，G1 在 MuJoCo 窗口按一次 `9` 解除弹力带。确认机器人能独立站稳。
4. 焦点切回终端 3，按住 `W` 前进，松开等待超时或按空格停车。面板显示发出的目标速度，实际运动请观察仿真窗口。

## 快捷键

| 按键 | 功能 |
|---|---|
| `1` / `2` / `3` | 切换到站立、坐下或 RL 控制器，保留广播器 |
| `W` / `S` | 前进、后退，默认 0.5 m/s |
| `A` / `D` | 左移、右移，默认 0.3 m/s |
| `Q` / `E` | 左转、右转，默认 0.5 rad/s |
| `+` 或 `=` / `-` | 提高或降低速度，默认 5 档，共 10 档 |
| 空格 | 速度立即归零，保留当前控制器 |
| `0` | 停用三个已知运动控制器中的活动项。G1 失去支撑可能倒地 |
| `Esc` 或 `Ctrl+C` | 发送零速度后退出面板，保留当前控制器 |

**G1 的限制** 当前 `rl.yaml` 中坐下和站立控制器的目标姿态相同。按 `2` 只切换到已有的坐下控制器，无法让 G1 实际坐下。无支撑站立时请用空格停车。

## 各机型配置

启动时只加载选定机型的键盘配置。编辑后重启面板即可生效，非软链接安装还要重新构建对应的描述包。

| 机型 | 配置文件 | 前后速度范围 (m/s) | 横移速度范围 (m/s) | 转向速度范围 (rad/s) |
|---|---|---|---|---|
| G1 | [keyboard_teleop.yaml](../../../robots/g1_description/config/keyboard_teleop.yaml) | -1.25 至 1.65 | -0.65 至 0.65 | -1.55 至 1.55 |
| Go2 | [keyboard_teleop.yaml](../../../robots/go2_description/config/keyboard_teleop.yaml) | -1.0 至 1.0 | -1.0 至 1.0 | -3.14 至 3.14 |

- `cmd_vel.range` 为最高档的负向和正向端点。键盘工具不读取 `policy.yaml`。策略在组装观测时仍会独立限幅。
- `cmd_vel.default` 依次指定默认档前后、横移、转向的速度绝对值。低档按比例缩小，高档从默认速度线性增加到相应方向的端点。若端点幅值小于默认值，按该端点限制默认速度。
- `speed.default_gear` 和 `speed.max_gear` 设置初始档和最高档。`controller_bindings` 绑定四个控制器操作键，键值使用带引号的单个字母或数字，避开运动键和重复键。
- `publish_rate` 设置速度发布频率，`key_timeout_s` 设置按键超时。手柄单独使用同目录的 `joystick_teleop.yaml`。

## 状态和超时

- 面板中的机型由启动参数指定，`joint_states` 只用于显示关节数量、更新频率和检查数据是否过期。面板显示关节广播频率、活动控制器、推理耗时、更新周期和故障原因。控制器名称以 `list_controllers` 的实际返回为准。
- 方向键指令只在 RL 活动且诊断正常时以 20 Hz 发布。终端依靠按键重复，只保留最近一个方向。最后一次方向输入后默认 0.3 秒归零。若键盘首个重复延迟较长，可用 `ros2 run legged_keyboard_teleop keyboard_teleop g1 --ros-args -p key_timeout_s:=0.6`。允许范围为 0.05 到 1.0 秒，增大会延长松键后的停车等待时间。
- 控制器状态超过 1 秒未刷新，或关节状态、RL 诊断超过 0.5 秒未刷新时，面板清零运动指令。发生 RL 故障时先排除原因，再停用并重新激活控制器。诊断正常无法证明机器人没有摔倒。
- 看到 `Other cmd_vel publisher` 时，退出其他遥控工具或用 `enable_teleop:=false` 重新启动控制栈。冲突期间面板暂停速度和控制器激活请求，无法阻止其他节点发送速度。
- 节点使用相对话题和服务名。使用命名空间时，为面板和控制栈配置相同的命名空间，必要时重映射 `cmd_vel`、`joint_states` 和 `rl_controller/diagnostics`。
