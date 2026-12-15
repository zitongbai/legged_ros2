"""ROS 2 and curses share one event loop. Never wait synchronously for a service."""

from collections import deque
import curses
import os
import signal
import sys
from time import monotonic

from geometry_msgs.msg import Twist
from legged_msgs.msg import RLDiagnostics
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

from .controller_client import Controllers
from .dashboard import draw
from .key_state import local_keys
from .keyboard import AXES, DIRECTIONS, Keyboard, ZERO


def load_keyboard(node):
    def param(name):
        return node.get_parameter(name).value

    rate = param('publish_rate')
    if not 1 <= rate <= 200:
        raise ValueError('publish_rate must be between 1 and 200 Hz')
    bindings = node.get_parameters_by_prefix('controller_bindings')
    keys = Keyboard(
        param('key_timeout_s'), param('speed.default_gear'), param('speed.max_gear'),
        param('cmd_vel.default'), [param(f'cmd_vel.range.{axis}') for axis in AXES],
        {name: binding.value for name, binding in bindings.items()})
    velocity = param('velocity_controllers')
    if (not velocity or not set(velocity) <= set(keys.motion) or
            len(set(velocity)) != len(velocity)):
        raise ValueError('Expected distinct velocity_controllers with bindings')
    return keys, 1.0 / rate, velocity


class Teleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop', automatically_declare_parameters_from_overrides=True)
        self.robot = self.get_parameter('robot_label').value
        for name, default in [('language', 'en'), ('input_mode', 'auto')]:
            if not self.has_parameter(name):
                self.declare_parameter(name, default)
        self.language = self.get_parameter('language').value
        self.input_mode = self.get_parameter('input_mode').value
        if self.language not in ('en', 'zh') or self.input_mode not in ('auto', 'terminal'):
            raise ValueError('Expected language=en|zh and input_mode=auto|terminal')
        self.key_state = None
        self.joint_count = 0
        self.keys, self.period, self.velocity = load_keyboard(self)
        self.controllers = Controllers(self)
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 1)
        self.create_subscription(JointState, 'joint_states', self.joints, qos_profile_sensor_data)
        for name in self.velocity:
            self.create_subscription(
                RLDiagnostics, f'{name}/diagnostics',
                lambda msg, key=name: self.diagnostics(key, msg), qos_profile_sensor_data)
        self.joint_times = deque(maxlen=300)
        self.diag = {}
        self.diag_time = {}
        self.conflict = False
        self.command = ZERO
        self.next_publish = 0.0
        self.next_graph_check = 0.0

    def joints(self, msg):
        self.joint_count = len(msg.name)
        self.joint_times.append(monotonic())

    def diagnostics(self, name, msg):
        self.diag[name] = msg
        self.diag_time[name] = monotonic()

    def active_velocity(self):
        active = [c for c in self.keys.motion if self.controllers.states.get(c) == 'active']
        return active[0] if len(active) == 1 and active[0] in self.velocity else None

    def blocked(self, now):
        if self.conflict:
            return 'Other cmd_vel publisher! Use enable_teleop:=false'
        if self.controllers.switching:
            return 'Switching controllers'
        if not self.controllers.fresh(now):
            return 'Waiting for controller manager'
        name = self.active_velocity()
        if not name:
            return 'Motion keys require active RL'
        if not self.joint_times or now - self.joint_times[-1] >= 0.5:
            return 'No recent joint states'
        if now - self.diag_time.get(name, -float('inf')) >= 0.5:
            return 'No recent RL diagnostics'
        if self.diag[name].safety_triggered:
            return 'RL FAULT  ' + self.diag[name].safety_reason
        return ''

    def publish(self, velocity):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = velocity
        self.publisher.publish(msg)
        self.command = velocity

    def clear_keys(self):
        if self.key_state is not None:
            self.key_state.inhibited.update(self.keys.pressed)
        self.keys.stop()

    def stop(self):
        self.clear_keys()
        if not self.conflict or self.command != ZERO:
            self.publish(ZERO)

    def handle_key(self, key, now):
        if key == '\t':
            self.language = 'zh' if self.language == 'en' else 'en'
        elif key in self.keys.modes:
            self.stop()
            if not self.conflict or self.keys.modes[key] is None:
                self.diag_time.clear()
                self.controllers.request(self.keys.modes[key], now)
        elif key == ' ':
            self.stop()
            self.controllers.message = ''
        elif key not in DIRECTIONS or not self.blocked(now):
            self.keys.press(key, now)

    def tick(self, now):
        self.controllers.poll(now)
        if now >= self.next_graph_check:
            self.conflict = self.count_publishers(self.publisher.topic_name) > 1
            self.next_graph_check = now + 0.1
        if self.key_state is not None:
            self.keys.refresh(self.key_state.held(self.keys.pressed), now)
        if self.blocked(now):
            self.clear_keys()
            if self.command != ZERO:
                self.publish(ZERO)
            return
        velocity = self.keys.velocity(now)
        # A release clears its own axis immediately, even between periodic publishes.
        released = any(old and not new for old, new in zip(self.command, velocity))
        if released or now >= self.next_publish:
            self.publish(velocity)
            self.next_publish = now + self.period if released else self.next_publish + self.period
            if self.next_publish <= now:
                self.next_publish = now + self.period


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
