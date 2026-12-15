"""ROS 2 and curses share one event loop. Never wait synchronously for a service."""

import argparse
from collections import deque
import curses
import os
from pathlib import Path
import signal
import sys
from time import monotonic

from ament_index_python.packages import (get_package_share_directory, get_packages_with_prefixes,
                                        PackageNotFoundError)
from geometry_msgs.msg import Twist
from legged_msgs.msg import RLDiagnostics
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
import yaml

from .controller_client import Controllers
from .dashboard import draw
from .keyboard import AXES, DIRECTIONS, Keyboard, RL, ZERO


def parse_robot(args):
    parser = argparse.ArgumentParser(description='Select the keyboard profile at startup.')
    profiles = sorted(name.removesuffix('_description')
                      for name, prefix in get_packages_with_prefixes().items()
                      if name.endswith('_description') and
                      (Path(prefix) / 'share' / name / 'config/keyboard_teleop.yaml').is_file())
    parser.add_argument('robot', choices=profiles, help='Robot configuration to load')
    return parser.parse_args(remove_ros_args(args=args)[1:]).robot


def load_keyboard(node, robot):
    share = Path(get_package_share_directory(f'{robot}_description'))
    path = share / 'config' / 'keyboard_teleop.yaml'
    try:
        config = yaml.safe_load(path.read_text())['legged_keyboard_teleop']['ros__parameters']

        def param(name):
            value = config
            for part in name.split('.'):
                value = value[part]
            return node.declare_parameter(name, value).value

        rate = param('publish_rate')
        if not 1 <= rate <= 200:
            raise ValueError('publish_rate must be between 1 and 200 Hz')
        keys = Keyboard(
            param('key_timeout_s'), param('speed.default_gear'), param('speed.max_gear'),
            param('cmd_vel.default'), [param(f'cmd_vel.range.{axis}') for axis in AXES],
            {name: param(f'controller_bindings.{name}') for name in config['controller_bindings']})
        return keys, 1.0 / rate
    except (KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        raise ValueError(f'Invalid keyboard configuration {path}: {error}') from error


class Teleop(Node):
    def __init__(self, robot):
        super().__init__('legged_keyboard_teleop')
        self.robot = robot.capitalize()
        self.joint_count = 0
        self.keys, self.period = load_keyboard(self, robot)
        self.controllers = Controllers(self)
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 1)
        self.create_subscription(JointState, 'joint_states', self.joints, qos_profile_sensor_data)
        self.create_subscription(
            RLDiagnostics, 'rl_controller/diagnostics', self.diagnostics, qos_profile_sensor_data)
        self.joint_times = deque(maxlen=300)
        self.diag = None
        self.diag_time = -float('inf')
        self.conflict = False
        self.command = ZERO
        self.next_publish = 0.0
        self.next_graph_check = 0.0

    def joints(self, msg):
        self.joint_count = len(msg.name)
        self.joint_times.append(monotonic())

    def diagnostics(self, msg):
        self.diag = msg
        self.diag_time = monotonic()

    def blocked(self, now):
        if self.conflict:
            return 'Other cmd_vel publisher! Use enable_teleop:=false'
        if self.controllers.switching:
            return 'Switching controllers'
        if not self.controllers.fresh(now):
            return 'Waiting for controller manager'
        if self.controllers.states.get(RL) != 'active':
            return 'Motion keys require active RL'
        if not self.joint_times or now - self.joint_times[-1] >= 0.5:
            return 'No recent joint states'
        if now - self.diag_time >= 0.5:
            return 'No recent RL diagnostics'
        if self.diag.safety_triggered:
            return 'RL FAULT  ' + self.diag.safety_reason
        return ''

    def publish(self, velocity):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = velocity
        self.publisher.publish(msg)
        self.command = velocity

    def stop(self):
        self.keys.stop()
        if not self.conflict or self.command != ZERO:
            self.publish(ZERO)

    def handle_key(self, key, now):
        if key in self.keys.modes:
            self.stop()
            if not self.conflict or self.keys.modes[key] is None:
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
        if self.blocked(now):
            self.keys.stop()
            if self.command != ZERO:
                self.publish(ZERO)
        elif self.command != ZERO and now >= self.keys.expires:
            self.stop()
            self.next_publish = now + self.period
        elif now >= self.next_publish:
            self.publish(self.keys.velocity(now))
            self.next_publish += self.period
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
        node.tick(now)
        code = screen.getch()
        if code in (27, 3):
            return
        if 0 <= code < 128:
            node.handle_key(chr(code).lower(), now)
        if now >= repaint:
            draw(screen, node, now)
            repaint = now + 0.1


def main(args=None):
    robot = parse_robot(sys.argv if args is None else [sys.argv[0], *args])
    if not (sys.stdin.isatty() and sys.stdout.isatty()) or os.getenv('TERM') in (None, 'dumb'):
        sys.exit('Run keyboard_teleop in an interactive terminal (use ssh -t for remote shells).')
    # Keep the publisher alive until the final stop, including Ctrl+C and SIGTERM.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    signal.signal(signal.SIGHUP, signal.default_int_handler)
    node = None
    try:
        try:
            node = Teleop(robot)
        except (PackageNotFoundError, OSError, ValueError) as error:
            sys.exit(str(error))
        curses.wrapper(run, node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        rclpy.shutdown()
