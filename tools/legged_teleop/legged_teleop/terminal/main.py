"""Interactive terminal frontend."""

import curses
import os
import signal
import sys
from time import monotonic

import rclpy
from rclpy.signals import SignalHandlerOptions

from ..control import Teleop
from .dashboard import draw
from .key_state import local_keys


def run(screen, node):
    curses.set_escdelay(30)
    screen.nodelay(True)
    try:
        curses.curs_set(0)
    except curses.error:
        pass
    if curses.has_colors():
        curses.use_default_colors()
        for index, color in enumerate((curses.COLOR_CYAN, curses.COLOR_GREEN,
                                       curses.COLOR_YELLOW, curses.COLOR_RED), start=1):
            curses.init_pair(index, color, -1)
    repaint = 0.0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.005)
        now = monotonic()
        # Read chords together but never let queued input starve the ROS loop.
        for _ in range(32):
            code = screen.getch()
            if code == -1:
                break
            if code in (27, 3):
                return
            if 0 <= code < 128:
                node.handle_key(chr(code).lower(), now)
        node.tick(now)
        if now >= repaint:
            draw(screen, node, now)
            repaint = now + 0.1


def attach_terminal():
    # ros2 launch pipes the child's standard streams. Curses needs the actual
    # controlling terminal for both keystrokes and screen updates.
    if os.getenv('TERM') in (None, 'dumb'):
        raise OSError('No interactive terminal')
    if sys.stdin.isatty() and sys.stdout.isatty():
        return
    fd = os.open('/dev/tty', os.O_RDWR)
    try:
        os.dup2(fd, sys.stdin.fileno())
        os.dup2(fd, sys.stdout.fileno())
    finally:
        os.close(fd)


def main(args=None):
    try:
        attach_terminal()
    except OSError as error:
        sys.exit(f'Keyboard teleop requires an interactive terminal (ssh -t): {error}')
    # Keep the publisher alive until the final stop, including Ctrl+C and SIGTERM.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    signal.signal(signal.SIGHUP, signal.default_int_handler)
    node = None
    try:
        try:
            node = Teleop()
        except (TypeError, ValueError) as error:
            sys.exit(str(error))
        if node.input_mode == 'auto':
            node.key_state = local_keys()
        curses.wrapper(run, node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop()
            if node.key_state is not None:
                node.key_state.close()
            node.destroy_node()
        rclpy.shutdown()
