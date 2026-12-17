"""Publish one planar reference stream for fixed goals, velocity and hold."""

from math import atan2, cos, hypot, isfinite, pi, sin
from time import monotonic

from geometry_msgs.msg import PoseStamped, Twist
from legged_msgs.msg import GoalStatus
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, Header


def stamp_ns(stamp):
    if stamp.sec < 0 or stamp.nanosec >= 1_000_000_000:
        return -1
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def planar(pose):
    p, q = pose.position, pose.orientation
    norm = hypot(q.x, q.y, q.z, q.w)
    if not all(map(isfinite, (p.x, p.y, p.z, norm))) or norm < 1e-6:
        return None
    x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
    return p.x, p.y, atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


class Lookahead:
    def __init__(self, linear_s, angular_s, distance, angle):
        if not all(isfinite(x) and x > 0 for x in (linear_s, angular_s, distance, angle)) or angle > pi:
            raise ValueError('Invalid goal lookahead or limits')
        self.linear, self.angular = linear_s, angular_s
        self.distance, self.angle = distance, angle

    def target(self, pose, vx, vy, wz):
        if not all(map(isfinite, (vx, vy, wz))):
            raise ValueError('Non-finite command')
        x, y, yaw = pose
        speed = hypot(vx, vy)
        scale = min(self.linear, self.distance / speed) if speed else 0.0
        dx, dy = vx * scale, vy * scale
        return (x + cos(yaw)*dx - sin(yaw)*dy, y + sin(yaw)*dx + cos(yaw)*dy,
                yaw + max(-self.angle, min(self.angle, wz * self.angular)))


class GoalManager(Node):
    def __init__(self):
        super().__init__('goal_manager')

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.frame = param('goal_frame', 'odom')
        self.timeout = param('anchor_timeout_s', 0.2)
        self.cmd_timeout = param('cmd_vel_timeout_s', 0.3)
        rate = param('publish_rate_hz', 50.0)
        if not self.frame or not all(isfinite(x) and x > 0 for x in (
                self.timeout, self.cmd_timeout, rate)):
            raise ValueError('Invalid goal frame, timeout or publish rate')
        self.project = Lookahead(param('linear_lookahead_s', 2.0), param('angular_lookahead_s', 1.5),
                                 param('max_goal_distance', 1.5), param('max_goal_yaw', 1.0))
        self.active = False
        self.reset(None)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        session_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(PoseStamped, 'goal_reference', qos)
        self.create_subscription(Header, param('session_topic', 'goal_session'),
                                 self.session, session_qos)
        self.create_subscription(PoseStamped, 'anchor_pose_propagated', self.anchor, qos)
        self.create_subscription(PoseStamped, 'goal_pose', self.goal, 1)
        self.create_subscription(Twist, 'cmd_vel', self.command, qos)
        self.create_subscription(Empty, 'robot_odom_bridge/odom_reset', self.reset, 1)
        self.create_subscription(Empty, '~/cancel_goal', self.cancel, 1)
        legacy_cancel = param('cancel_topic', '')
        if legacy_cancel:
            self.create_subscription(Empty, legacy_cancel, self.cancel, 1)
        self.create_timer(1.0 / rate, self.tick)
        self.status = self.create_publisher(GoalStatus, '~/status', 1)
        self.create_timer(0.1, self.report)

    def report(self):
        now = self.get_clock().now()
        out = GoalStatus()
        out.header.stamp = now.to_msg()
        out.header.frame_id = self.frame
        if not self.active:
            out.mode = 'inactive'
        elif not self.ready(now.nanoseconds) or self.target is None:
            out.mode = 'waiting'
        else:
            out.mode = self.mode
            out.x, out.y, out.yaw = self.target
        self.status.publish(out)

    def reset(self, _):
        self.pose = self.target = self.velocity = None
        self.since = self.get_clock().now().nanoseconds
        self.last_goal = self.since
        self.mode = 'hold'

    def session(self, header):
        self.reset(None)
        start = stamp_ns(header.stamp)
        self.active = header.frame_id == self.frame and start >= 0
        if self.active:
            self.since = self.last_goal = start

    def anchor(self, msg):
        self.stamp = stamp_ns(msg.header.stamp)
        self.pose = planar(msg.pose) if msg.header.frame_id == self.frame else None

    def ready(self, now):
        return (self.active and self.pose is not None and self.stamp >= self.since and
                0 <= now - self.stamp <= self.timeout * 1e9)

    def cancel(self, _):
        now = self.get_clock().now().nanoseconds
        self.last_goal = now
        self.velocity = None
        self.mode = 'hold'
        self.target = self.pose if self.ready(now) else None

    def goal(self, msg):
        now = self.get_clock().now().nanoseconds
        stamp = stamp_ns(msg.header.stamp)
        if (msg.header.frame_id != self.frame or not self.ready(now) or
                not self.last_goal < stamp <= now):
            return
        target = planar(msg.pose)
        if target is not None:
            self.mode = 'pose'
            self.target = target
            self.last_goal = stamp
            self.velocity = None

    def command(self, cmd):
        v = cmd.linear.x, cmd.linear.y, cmd.angular.z
        if not all(map(isfinite, v)) or not any(v):
            # Idle publishers must not cancel a point selected in RViz.
            if self.mode == 'velocity':
                self.cancel(None)
            return
        now = self.get_clock().now().nanoseconds
        if self.ready(now):
            self.mode = 'velocity'
            self.velocity = v
            self.cmd_stamp = self.last_goal = now
            self.cmd_received = monotonic()

    def tick(self):
        now = self.get_clock().now()
        if not self.ready(now.nanoseconds):
            if self.mode != 'hold' or self.target is not None:
                self.cancel(None)
            return
        if self.mode == 'velocity':
            age = (now.nanoseconds - self.cmd_stamp) * 1e-9
            if not 0 <= age <= self.cmd_timeout or monotonic() - self.cmd_received > self.cmd_timeout:
                self.cancel(None)
            else:
                self.target = self.project.target(self.pose, *self.velocity)
        if self.target is None:
            self.target = self.pose
        x, y, yaw = self.target
        out = PoseStamped()
        out.header.frame_id = self.frame
        out.header.stamp = now.to_msg()
        out.pose.position.x, out.pose.position.y = x, y
        out.pose.orientation.z, out.pose.orientation.w = sin(yaw/2), cos(yaw/2)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = GoalManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
