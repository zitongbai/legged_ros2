"""Bilingual keyboard status panel. Keep ROS names and raw fault details intact."""

import curses
import unicodedata


MESSAGES = {
    'Other cmd_vel publisher! Use enable_teleop:=false': '检测到其他速度发布者，请关闭其他遥控',
    'Switching controllers': '正在切换控制器',
    'Waiting for controller manager': '等待控制器管理器',
    'Motion keys require active RL': '请先激活 RL 控制器',
    'No recent joint states': '关节状态已过期',
    'No recent RL diagnostics': 'RL 诊断已过期',
    'RL ready': 'RL 已就绪',
    'RL FAULT  ': 'RL 故障  ',
    'Switch service unavailable': '控制器切换服务不可用',
    'Already in requested mode': '已处于目标模式',
    'Checking perception': '检查感知输入中',
    'Perception check unavailable': '感知检查服务不可用',
    'Perception check cancelled': '已取消感知检查',
    'Perception not ready': '感知未就绪',
    'Switch rejected': '切换请求被拒绝',
    'Switch timed out': '切换超时',
    'List timed out': '获取控制器列表超时',
    'Switching to no motion controller': '正在停用运动控制器',
    'Switching to ': '正在切换至 ',
    'No motion controller': '运动控制器未激活',
    'Switching...': '切换中…',
    'Waiting for manager': '等待控制器管理器',
    'Stand': '站立', 'Sit': '坐下', 'Off': '停用', 'Deactivate': '停用',
}


def translate(text):
    if text in MESSAGES:
        return MESSAGES[text]
    for prefix in ('RL FAULT  ', 'Switching to ', 'Perception not ready'):
        if text.startswith(prefix):
            return MESSAGES[prefix] + text[len(prefix):]
    if text.endswith(' unavailable'):
        return text.removesuffix(' unavailable') + ' 不可用'
    return text


def fit(text, width, pad=False):
    """Clip by terminal cells so CJK text cannot overwrite the next row."""
    for index, char in enumerate(text):
        cells = 2 if unicodedata.east_asian_width(char) in ('W', 'F') else 1
        if cells > width:
            text = text[:index]
            break
        width -= cells
    return text + (' ' * width if pad else '')


def label(name):
    base = name.removesuffix('_controller').removesuffix('_static')
    return base.upper() if base in ('rl', 'amp') else base.title()


def draw(screen, node, now):
    height, columns = screen.getmaxyx()
    screen.erase()
    width = min(74, columns - 1)
    left = max(0, (columns - width) // 2)
    cyan, green, yellow, red = (
        [curses.color_pair(i) for i in range(1, 5)] if curses.has_colors() else [0] * 4)
    bold = curses.A_BOLD
    zh = node.language == 'zh'

    def tr(text):
        return translate(text) if zh else text

    def line(row, text, style=0):
        if row < height and width > 0:
            try:
                screen.addnstr(row, left, fit(text, width, row == 0), width, style)
            except curses.error:
                pass

    ctrl = node.controllers
    reason = node.blocked(now)
    online = ctrl.fresh(now)
    active = [key for key in node.keys.motion if ctrl.states.get(key) == 'active']
    mode = ', '.join(active) or tr('No motion controller')
    if not online:
        mode = tr('Switching...' if ctrl.switching else 'Waiting for manager')
    title = ' 键盘遥控   Tab English' if zh else ' KEYBOARD TELEOP   Tab 中文'
    line(0, title, cyan | bold | curses.A_REVERSE)
    joints = '关节' if zh else 'joints'
    line(2, f'  {node.robot}  /  {node.joint_count} {joints}    {mode}', bold)
    stamps = node.joint_times
    hz = '--'
    if len(stamps) > 1 and now - stamps[-1] < 0.5 and stamps[-1] > stamps[0]:
        hz = f'{(len(stamps)-1)/(stamps[-1]-stamps[0]):.0f}'
    info = 'RL 诊断  --' if zh else 'RL diagnostics  --'
    name = node.active_velocity()
    if online and name and now - node.diag_time.get(name, -float('inf')) < 0.5:
        diag = node.diag[name]
        inference, period = ('推理', '周期') if zh else ('Inference', 'Period')
        info = (f'{inference} {diag.inference_time_ms:.3f} ms  '
                f'{period} {diag.update_period_ms:.1f} ms')
    line(3, f'  {joints.title()}  {hz} Hz    {info}')
    alert = node.conflict or reason.startswith('RL FAULT')
    color = red if alert else yellow if reason else green
    line(4, '  ' + tr(reason or 'RL ready'), bold | color)
    line(5, '  ' + tr(ctrl.message), yellow)
    compact = height < 17 or width < 54
    keys = node.keys
    labels = {key: tr(label(key)) for key in keys.motion}
    labels[None] = tr('Off' if compact else 'Deactivate')
    shortcuts = '   '.join(f'{key} {labels[name]}' for key, name in keys.modes.items())
    line(6, f'  {shortcuts}', cyan | bold)
    linear, angular = ('线速度', '角速度') if zh else ('Linear', 'Turn')
    gears = (f'  -/+ {linear} {keys.linear_gear}/{keys.max_gear}'
             f'    [ ] {angular} {keys.angular_gear}/{keys.max_gear}')
    stop = '  空格 停车    Esc 停车并退出' if zh else '  Space stop   Esc stop and quit'
    if compact:
        line(7, '  WASD 移动   Q/E 转向' if zh else '  WASD move   Q/E turn')
        line(8, gears)
        line(9, stop, bold)
        line(10, '  建议放大至 55 x 17' if zh else '  Enlarge to 55 x 17', yellow)
    else:
        line(8, '  W/S 前后    A/D 横移    Q/E 转向' if zh
             else '  W/S forward/back    A/D strafe    Q/E turn')
        line(9, gears, cyan | bold)
        line(10, stop, bold)
        for i, (axis, unit) in enumerate((('VX', 'm/s'), ('VY', 'm/s'), ('WZ', 'rad/s'))):
            value = node.command[i]
            limit = abs(keys.ranges[i][int(value > 0)])
            count = round(12 * abs(value) / limit)
            bar = ('=' * count if value < 0 else '').rjust(12) + '|' + (
                '=' * count if value > 0 else '').ljust(12)
            line(12 + i, f'  {axis}   {value:+.2f} {unit:<5}  [{bar}]', cyan if value else 0)
        if node.key_state is not None:
            hint = 'X11 多键按住，松开生效' if zh else 'X11 multi-key hold and release'
        else:
            hint = ('终端按键独立超时' if zh else 'Terminal per-key timeout') + f' {keys.timeout:.2f} s'
        pressed = '+'.join(k.upper() for k in keys.pressed) or '--'
        line(16, f'  {hint}    {pressed}', curses.A_DIM)
    screen.refresh()
