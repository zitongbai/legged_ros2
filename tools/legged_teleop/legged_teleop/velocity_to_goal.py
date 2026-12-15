"""Map each fresh body-frame Twist to a bounded odom target, without integration."""

from math import atan2, cos, hypot, isfinite, pi, sin

from geometry_msgs.msg import PoseStamped, Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty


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
        self.hold = None

    def target(self, pose, vx, vy, wz):
        if not all(map(isfinite, (vx, vy, wz))):
            raise ValueError('Non-finite command')
        if vx == vy == wz == 0:
            if self.hold is None:
                self.hold = pose
            return self.hold
        self.hold = None
        x, y, yaw = pose
        speed = hypot(vx, vy)
        scale = min(self.linear, self.distance / speed) if speed else 0.0
        dx, dy = vx * scale, vy * scale
        return (x + cos(yaw)*dx - sin(yaw)*dy, y + sin(yaw)*dx + cos(yaw)*dy,
                yaw + max(-self.angle, min(self.angle, wz * self.angular)))


class VelocityToGoal(Node):
    def __init__(self):
        super().__init__('velocity_to_goal')

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.frame = param('goal_frame', 'odom')
        self.timeout = param('anchor_timeout_s', 0.2)
        if not self.frame or not isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('Invalid anchor configuration')
        self.project = Lookahead(param('linear_lookahead_s', 2.0), param('angular_lookahead_s', 1.5),
                                 param('max_goal_distance', 1.5), param('max_goal_yaw', 1.0))
        self.reset(None)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(PoseStamped, 'teleop/goal_pose', qos)
        self.create_subscription(PoseStamped, 'anchor_pose_propagated', self.anchor, qos)
        self.create_subscription(Twist, 'cmd_vel', self.command, qos)
        self.create_subscription(Empty, 'robot_odom_bridge/odom_reset', self.reset, 1)
        self.create_subscription(Empty, 'teleop/reset_goal', self.reset, 1)

    def reset(self, _):
        self.pose = None
        self.project.hold = None
        self.since = self.get_clock().now().nanoseconds

    def anchor(self, msg):
        self.stamp = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        self.pose = planar(msg.pose) if msg.header.frame_id == self.frame else None

    def command(self, cmd):
        # One publication per command. A dead publisher cannot keep the watchdog alive.
        now = self.get_clock().now()
        if (self.pose is None or self.stamp < self.since or
                not 0 <= now.nanoseconds - self.stamp <= self.timeout * 1e9):
            self.project.hold = None
            return
        try:
            x, y, yaw = self.project.target(self.pose, cmd.linear.x, cmd.linear.y, cmd.angular.z)
        except ValueError:
            self.project.hold = None
            return
        out = PoseStamped()
        out.header.frame_id = self.frame
        out.header.stamp = now.to_msg()
        out.pose.position.x, out.pose.position.y = x, y
        out.pose.orientation.z, out.pose.orientation.w = sin(yaw/2), cos(yaw/2)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = VelocityToGoal()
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
