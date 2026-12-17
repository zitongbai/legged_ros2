# G1 和 Go2 键盘遥控

`legged_teleop` 在一个终端里切换运动控制器、发送速度并显示 RL 诊断。从机器人描述包启动 `keyboard_teleop.launch.py`，由描述包将自己的 `config/keyboard_teleop.yaml` 传给通用 launch。需要临时更换配置时可追加 `config_file:=/完整路径/keyboard_teleop.yaml`。请在单独的交互终端运行，远程连接时使用 `ssh -t`。它通过 ROS 2 控制器管理器和 `cmd_vel` 工作，不直接写电机指令。

## 在仿真中启动

### MuJoCo 4 和 Studio

先完成 [MuJoCo 4 安装](../../mujoco4.md)。在两个 Zsh 终端中分别加载环境。Studio 默认内置遥控。使用独立键盘时，在启动仿真时传入 `studio_teleop:=false`，避免两个节点同时发布速度。Go2 将两条启动命令中的 `g1_description` 换成 `go2_description`。

```zsh
cd ~/deploy_ws
source /opt/ros/humble/setup.zsh
source install/local_setup.zsh
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=195
```

在终端一启动仿真。

```zsh
ros2 launch g1_description bringup_sim.launch.py studio_teleop:=false
```

在终端二启动中文键盘面板。省略 `language:=zh` 时默认英文，按 `Tab` 可随时切换。

```zsh
ros2 launch g1_description keyboard_teleop.launch.py language:=zh
```

G1 默认 AMP 从 `policy_pose` 开始。保持 `HELD` 时，在键盘终端按 `3`，等面板显示“RL 已就绪”。切到 **Studio 窗口按空格** 开始物理步进，再回到键盘终端控制运动。**键盘终端的空格** 清零速度并取消固定目标。保持期间物理积分冻结，等待不会让机器人完成站立动作。

需要在仿真中使用 G1 Evolution 时，按[地形与感知仿真步骤](../../mujoco4.md#g1-通过键盘使用-evolution)启动并等待高程图，再按 `4`。使用速度转目标时请在 Studio 保持并停用策略后再退出键盘，避免目标断流触发保护。

### Unitree Sim2Sim

先完成 [Unitree Sim2Sim 安装](../../../third_party/README.md#unitree-sim2sim)。如果刚更新了工作区，在工作区根目录加载平时使用的 ROS 环境，然后运行 `colcon build --symlink-install --packages-up-to legged_teleop g1_description go2_description`。

下面三个 Bash 或 Zsh 终端都从仓库根目录启动。仅在确认隔离的本机仿真域中启用低层写入。仿真器默认使用域 1 和回环接口 `lo`。如果已设置 `ROS_DOMAIN_ID`，请确保它和仿真器一致。

**终端 1** 启动一台仿真机器人。Go2 使用 `./scripts/sim/run_unitree.sh go2`，G1 使用以下命令。

```bash
./scripts/sim/run_unitree.sh g1 --elastic-band
```

**终端 2** 启动对应的控制栈。Go2 将下方的 `g1_description` 替换为 `go2_description`。关闭手柄遥控，避免多个节点同时发布速度。

```bash
source scripts/sim/env_unitree.sh
ros2 launch g1_description bringup_rl.launch.py enable_lowlevel_write:=true enable_teleop:=false
```

**终端 3** 在下列两条命令中选择与控制栈对应的一条。机型参数只用于选择本地配置，通信目标由 ROS 域和命名空间决定。需要交互式终端，建议至少 55 列、17 行。

```bash
source scripts/sim/env_unitree.sh
ros2 launch g1_description keyboard_teleop.launch.py
# Go2 使用下面这条
# ros2 launch go2_description keyboard_teleop.launch.py
```

1. 面板显示机型和关节频率后，在终端 3 按 `1`，等约 5 秒完成站立轨迹。
2. **G1** 在 MuJoCo 窗口逐次按 `8` 放长弹力带，直到双脚着地，保留部分支撑。默认场景实测约 6 次。Go2 跳过此步。
3. 回到终端 3 按 `3`。看到活动控制器（G1 为 `amp_controller`，Go2 为 `rl_controller`）和 `RL ready` 后，G1 在 MuJoCo 窗口按一次 `9` 解除弹力带。确认机器人能独立站稳。
4. 焦点切回终端 3，按住 `W` 前进，按空格停车。面板显示发出的目标速度，实际运动请观察仿真窗口。

## 快捷键

| 按键 | 功能 |
|---|---|
| `Tab` | 切换中文和英文，保留档位和当前运动指令 |
| `1` / `3` | 切换到站立或平地策略（G1 AMP、Go2 RL），保留广播器 |
| `4` | G1 切换到 Evolution，需位姿和高程图就绪 |
| `2` | 仅 Go2 切换到坐下控制器，G1 未绑定 |
| `W` / `S` | 前进、后退，默认 0.5 m/s |
| `A` / `D` | 左移、右移，默认 0.3 m/s |
| `Q` / `E` | 左转、右转，默认 0.5 rad/s |
| `-` / `+` 或 `=` | 降低 / 提高线速度档位，同时作用于前后和横移 |
| `[` / `]` | 降低 / 提高角速度档位，只作用于转向 |
| 空格 | 速度立即归零，保留当前控制器 |
| `0` | 停用当前活动的运动控制器。G1 失去支撑可能倒地 |
| `Esc` 或 `Ctrl+C` | 发送零速度后退出面板，保留当前控制器 |

G1 手柄的 `LB + X` 对应 AMP，`LB + Y` 对应 Evolution。键盘与手柄在切换到 Evolution 前都会[检查感知输入](../rl/customization.md#切换前检查)。检查未通过时保留当前控制器。

使用速度控制时，键盘空格发送零速度并保留当前控制器。固定目标模式下，空格不会取消已发送的目标。

## 组合按键

按住 `W+A+Q` 会同时前进、左移、左转。只松开 `A`，前进和转向继续。相反方向的键在同一轴上相互抵消，例如 `W+S+Q` 只左转。每一轴独立限幅，斜向移动时不缩小分量。两组速度均从 5 档开始，最高 10 档，移动中也能调档。

建议终端至少 55 列、17 行。面板底部显示输入模式和当前生效的键。

- **X11**。默认 `input_mode:=auto` 在本机 X11 桌面通过 `libX11` 确认本终端收到的方向键是否仍按下。松键后立即取消对应方向，切换到其他 X11 窗口时清零。按空格停车后，先松开原来的方向键再重新按下。
- **终端**。SSH、tmux、Wayland 或无法连接本机 X11 时自动使用此模式，也可指定 `input_mode:=terminal`。终端字符流没有松键事件，每个键从最后一次输入开始独立计时。默认 0.3 秒内的输入可叠加。若系统只重复最后一个键，其他键即使仍按着也会超时，无法持续组合长按。

## 各机型配置

启动时只加载选定机型的键盘配置。编辑后重启面板即可生效，非软链接安装还要重新构建对应的描述包。

| 机型 | 配置文件 | 前后速度范围 (m/s) | 横移速度范围 (m/s) | 转向速度范围 (rad/s) |
|---|---|---|---|---|
| G1 | [keyboard_teleop.yaml](../../../robots/g1_description/config/keyboard_teleop.yaml) | -1.25 至 1.65 | -0.65 至 0.65 | -1.55 至 1.55 |
| Go2 | [keyboard_teleop.yaml](../../../robots/go2_description/config/keyboard_teleop.yaml) | -1.0 至 1.0 | -1.0 至 1.0 | -3.14 至 3.14 |

- `cmd_vel.range` 为最高档的负向和正向端点。键盘工具不读取 `policy.yaml`。策略在组装观测时仍会独立限幅。
- `cmd_vel.default` 依次指定默认档前后、横移、转向的速度绝对值。低档按比例缩小，高档从默认速度线性增加到相应方向的端点。若端点幅值小于默认值，按该端点限制默认速度。
- `speed.default_gear` 和 `speed.max_gear` 设置初始档和最高档。`controller_bindings` 列出允许运动切换的控制器和必填的 `"off"`。`velocity_controllers` 列出可接收速度的控制器，名称必须在按键绑定中。仅当恰好一个已绑定的运动控制器活动、在该列表内且其 `<控制器名>/diagnostics` 正常时，才允许方向输入。面板按实际绑定显示快捷键，键值使用带引号的单个字母或数字，避开运动键和重复键。
- `publish_rate` 设置速度发布频率，`key_timeout_s` 设置按键超时。手柄单独使用同目录的 `joystick_teleop.yaml`。

## 状态和超时

- 面板中的机型由配置文件的 `robot_label` 指定，`joint_states` 只用于显示关节数量、更新频率和检查数据是否过期。面板显示关节广播频率、活动控制器、推理耗时、更新周期和故障原因。控制器名称以 `list_controllers` 的实际返回为准。
- 方向键指令只在 RL 活动且诊断正常时默认以 20 Hz 发布。方向归零时立即更新速度。终端模式若首次按键重复延迟较长，可用 `ros2 launch g1_description keyboard_teleop.launch.py key_timeout_s:=0.6`。允许范围为 0.05 到 1.0 秒，增大会延长终端模式下松键后的停车等待时间。
- 控制器状态超过 1 秒未刷新，或关节状态、RL 诊断超过 0.5 秒未刷新时，面板清零运动指令。发生 RL 故障时先排除原因，再停用并重新激活控制器。诊断正常无法证明机器人没有摔倒。
- 看到 `Other cmd_vel publisher` 时，退出其他遥控工具或用 `enable_teleop:=false` 重新启动控制栈。冲突期间面板暂停速度和控制器激活请求，无法阻止其他节点发送速度。
- 节点使用相对话题和服务名。使用命名空间时，为面板和控制栈配置相同的命名空间，必要时重映射 `cmd_vel`、`joint_states` 和 `<控制器名>/diagnostics`。

## 平面目标模式

目前 G1 的 AMP 直接消费 `cmd_vel`。以下功能供声明了 [goal_xy_heading](../rl/customization.md#平面目标观测) 的策略使用，切换目标来源不会改变网络的输入结构。

G1 的 RL 和仿真入口会自动启动 `goal_manager_node`。即使设置 `enable_teleop:=false` 关闭实机手柄入口，目标管理仍然可用。激活 Evolution 后默认保持当前位置和朝向，重新激活会清空旧目标。

- **点选目标**　在 RViz 用 **2D Goal Pose** 点击并拖动，或发送一次带当前时间戳的 `/goal_pose`（`geometry_msgs/msg/PoseStamped`，坐标系为 `odom`）。空闲键盘或手柄发出的零速度不会取消该目标。
- **速度遥控**　非零 `/cmd_vel` 会接管目标。松键归零或超过 0.3 秒未收到速度时，锁定当时的位置和朝向。重新点选前先松开方向键，否则下一个非零速度会再次接管。
- **取消目标**　在键盘终端按空格，或向 `/goal_manager/cancel_goal` 发布一次 `std_msgs/msg/Empty`。G1 也保留了原来的 `/evolution_controller/cancel_goal`。

[目标管理配置](../../../robots/g1_description/config/goal_manager.yaml) 将机身平面速度乘以 2 秒，按向量长度限制到 1.5 米，再按当前偏航转到世界坐标。角速度乘以 1.5 秒，限制在 ±1 弧度。节点按 50 Hz 发布 `/goal_reference`，可在 RViz 查看 **Goal reference**。若 `/anchor_pose_propagated` 超过 0.2 秒未更新，节点停止发布。控制器超过 0.5 秒收不到有效目标会触发阻尼保护，需恢复输入后重新激活。
