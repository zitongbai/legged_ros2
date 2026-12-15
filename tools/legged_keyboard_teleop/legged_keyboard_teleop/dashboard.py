"""Compact status panel with a plain-text fallback for monochrome terminals."""

import curses

from .keyboard import MOTION, RL, SIT, STAND


LABELS = {STAND: 'Stand', SIT: 'Sit', RL: 'RL'}


def draw(screen, node, now):
    height, columns = screen.getmaxyx()
    screen.erase()
    width = min(74, columns - 1)
    left = max(0, (columns - width) // 2)
    cyan, green, yellow, red = (
        [curses.color_pair(i) for i in range(1, 5)] if curses.has_colors() else [0] * 4)
    bold = curses.A_BOLD

    def line(row, text, style=0):
        if row < height and width > 0:
            try:
                screen.addnstr(row, left, text, width, style)
            except curses.error:  # The terminal may have resized mid-frame.
                pass

    ctrl = node.controllers
    reason = node.blocked(now)
    online = ctrl.fresh(now)
    active = [key for key in MOTION if ctrl.states.get(key) == 'active']
    mode = ', '.join(active) or 'No motion controller'
    if not online:
        mode = 'Switching...' if ctrl.switching else 'Waiting for manager'
    line(0, ' LEGGED  /  KEYBOARD TELEOP '.ljust(width), cyan | bold | curses.A_REVERSE)
    line(2, f'  {node.robot}  /  {node.joint_count} joints    {mode}', bold)
    stamps = node.joint_times
    hz = '--'
    if len(stamps) > 1 and now - stamps[-1] < 0.5 and stamps[-1] > stamps[0]:
        hz = f'{(len(stamps)-1)/(stamps[-1]-stamps[0]):.0f}'
    info = 'RL diagnostics  --'
    if online and RL in active and now - node.diag_time < 0.5:
        diag = node.diag
        info = f'Inference  {diag.inference_time_ms:.3f} ms  Period {diag.update_period_ms:.1f} ms'
    line(3, f'  Joints  {hz} Hz    {info}')
    alert = node.conflict or reason.startswith('RL FAULT')
    color = red if alert else yellow if reason else green
    line(4, '  ' + (reason or 'RL ready'), bold | color)
    line(5, '  ' + ctrl.message, yellow)
    compact = height < 17 or width < 54
    labels = {**LABELS, None: 'Off' if compact else 'Deactivate'}
    shortcuts = '   '.join(f'{key} {labels[name]}' for key, name in node.keys.modes.items())
    if compact:
        line(6, f'  {shortcuts}')
        line(7, '  WASD move   Q/E turn   +/- speed')
        line(8, '  Space stop   Esc quit')
        line(9, '  Enlarge to 55 x 17 for full view', yellow)
    else:
        line(6, f'  {shortcuts}', cyan | bold)
        line(8, '  W/S  forward / back       A/D  left / right')
        speed = f'{node.keys.gear:2d}/{node.keys.max_gear}'
        line(9, f'  Q/E  turn left / right    +/-  speed  {speed}')
        line(10, '  SPACE  stop velocity      ESC  stop and quit', bold)
        for i, (axis, unit) in enumerate((('VX', 'm/s'), ('VY', 'm/s'), ('WZ', 'rad/s'))):
            value = node.command[i]
            limit = abs(node.keys.ranges[i][int(value > 0)])
            count = round(12 * abs(value) / limit)
            bar = ('=' * count if value < 0 else '').rjust(12) + '|' + (
                '=' * count if value > 0 else '').ljust(12)
            line(12 + i, f'  {axis}   {value:+.2f} {unit:<5}  [{bar}]', cyan if value else 0)
        line(16, f'  Hold direction to move. Key timeout {node.keys.timeout:.2f} s.', curses.A_DIM)
    screen.refresh()
