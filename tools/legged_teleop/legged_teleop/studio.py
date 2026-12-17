"""Adapt Studio input to the same motion controls as the terminal."""

from math import cos, isfinite, sin
from time import monotonic

from geometry_msgs.msg import PoseStamped
from legged_msgs.msg import GoalStatus, StudioInput, StudioStatus
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data

from .control import Teleop
from .goal_manager import planar, stamp_ns
from .keyboard import DIRECTIONS


def transform(point, source, destination):
    """Express a planar point in another frame using a shared root pose."""
    x, y, yaw = point
    dx, dy = x - source[0], y - source[1]
    angle = destination[2] - source[2]
    return (destination[0] + cos(angle)*dx - sin(angle)*dy,
            destination[1] + sin(angle)*dx + cos(angle)*dy, yaw + angle)


class Studio(Teleop):
    def __init__(self):
        super().__init__('studio_teleop')
        self.release = 0
        self.buttons = sorted(self.keys.modes.items(), key=lambda pair: (not pair[1], pair[0]))
        self.inhibited = set()
        self.status = self.create_publisher(StudioStatus, 'sim/control/status', 1)
        self.goal = self.create_publisher(PoseStamped, 'goal_pose', 1)
        self.create_subscription(StudioInput, 'sim/control/input', self.input, 10)
        self.create_subscription(GoalStatus, 'goal_manager/status', self.feedback, 1)
        self.reference = None
        self.mapping = self.get_parameter_or('localization_mapping').value
        self.world = self.odom = None
        if self.mapping:
            self.create_subscription(PoseStamped, 'sim/root_pose', self.root, qos_profile_sensor_data)
            self.create_subscription(Odometry, 'odom', self.local, qos_profile_sensor_data)
        self.create_timer(min(0.01, self.period), lambda: self.tick(monotonic()))
        self.create_timer(0.05, self.report)

    def root(self, msg):
        self.world = planar(msg.pose), monotonic()

    def local(self, msg):
        self.odom = planar(msg.pose.pose), monotonic()

    def feedback(self, msg):
        self.reference = msg
        self.received = monotonic()

    def project(self, point, to_world):
        if not self.mapping:
            return point
        if any(not pose or pose[0] is None or monotonic() - pose[1] > 0.3
               for pose in (self.world, self.odom)):
            return None
        a, b = self.odom[0], self.world[0]
        return transform(point, a, b) if to_world else transform(point, b, a)

    def mode(self, now):
        if not self.reference or now - self.received > 0.4:
            return ''
        return self.reference.mode

    def select_goal(self, msg, now):
        reason = self.blocked(now)
        if reason or self.mode(now) not in ('hold', 'velocity', 'pose'):
            self.controllers.message = reason or 'Goal session not ready'
            return
        target = self.project((msg.x, msg.y, msg.yaw), False)
        if not target or not all(map(isfinite, target)):
            self.controllers.message = 'World / odom transform unavailable'
            return
        self.stop()
        out = PoseStamped()
        out.header.frame_id = self.reference.header.frame_id
        out.header.stamp = self.get_clock().now().to_msg()
        out.pose.position.x, out.pose.position.y, yaw = target
        out.pose.orientation.z, out.pose.orientation.w = sin(yaw/2), cos(yaw/2)
        self.goal.publish(out)
        self.controllers.message = ''

    def input(self, msg):
        now = monotonic()
        age = self.get_clock().now().nanoseconds - stamp_ns(msg.header.stamp)
        # /clock and input use different DDS writers and may arrive out of order.
        if not -50_000_000 <= age <= self.keys.timeout * 1e9:
            return
        held = set(msg.directions).intersection(DIRECTIONS)
        self.inhibited.intersection_update(held)
        if msg.release_id:
            if msg.release_id != self.release:
                self.handle_key(' ', now)
                self.controllers.refresh()
                self.release = msg.release_id
                self.started = now
                self.requested = False
            self.inhibited.update(held)
            return
        self.release = 0
        if msg.stop or msg.binding or msg.goal:
            self.inhibited.update(held)
            if msg.stop:
                self.handle_key(' ', now)
            elif msg.binding in self.keys.modes:
                self.handle_key(msg.binding, now)
            elif msg.goal:
                self.select_goal(msg, now)
            return
        if 1 <= msg.linear_gear <= self.keys.max_gear:
            self.keys.linear_gear = msg.linear_gear
        if 1 <= msg.angular_gear <= self.keys.max_gear:
            self.keys.angular_gear = msg.angular_gear
        self.keys.stop()
        if self.blocked(now):
            self.inhibited.update(held)
        else:
            for key in held - self.inhibited:
                self.keys.press(key, now)

    def report(self):
        now = monotonic()
        c = self.controllers
        out = StudioStatus()
        # Require a list reply after the release request and after any switch.
        if self.release and c.fresh(now) and c.updated > self.started:
            if any(c.states.get(name) == 'active' for name in self.keys.motion):
                if not self.requested:
                    self.request_switch(None, now)
                    self.requested = True
            else:
                out.released_id = self.release
        for key, name in self.buttons:
            out.names.append(name or 'Off')
            out.bindings.append(key)
            out.states.append(c.states.get(name, 'unavailable') if name else 'off')
        reason = self.blocked(now)
        active = self.active_velocity()
        fault = active in self.diag and self.diag[active].safety_triggered
        out.message = reason if fault or self.conflict else c.message or reason
        if not out.message and active:
            out.message = 'RL ready'
        out.linear_gear = self.keys.linear_gear
        out.angular_gear = self.keys.angular_gear
        out.max_gear = self.keys.max_gear
        out.linear_speed = self.keys.speed(0, 1)
        out.angular_speed = self.keys.speed(2, 1)
        out.mode = self.mode(now)
        if out.mode in ('hold', 'velocity', 'pose'):
            g = self.reference
            target = self.project((g.x, g.y, g.yaw), True)
            if target is None:
                out.mode = 'waiting'
            else:
                out.x, out.y, out.yaw = target
        self.status.publish(out)


def main():
    rclpy.init()
    node = Studio()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
