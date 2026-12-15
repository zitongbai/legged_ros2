"""Bridge FAST-LIO's IMU pose to the articulated robot root."""

from collections import deque
from threading import Lock

from geometry_msgs.msg import PoseStamped, TransformStamped
from legged_mapping.ground_frame import ground_transform, Velocity
from legged_mapping.stamped_tf import matrix, set_pose, StampedTF, timestamp, xyz
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Empty
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster, TransformException
import yaml


def transform(parent, child, stamp, pose):
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.header.stamp = stamp
    msg.child_frame_id = child
    set_pose(msg.transform.translation, msg.transform.rotation, pose)
    return msg


class RobotOdomBridge(Node):

    def __init__(self):
        super().__init__('robot_odom_bridge')
        path = self.declare_parameter('config_file', '').value
        if not path:
            raise ValueError('Missing config_file for robot localization')
        with open(path) as stream:
            cfg = yaml.safe_load(stream)
        if not isinstance(cfg, dict):
            raise ValueError('Expected a localization configuration mapping')

        def param(name, default):
            return self.declare_parameter(name, cfg.get(name, default)).value

        self.root = cfg.get('root_frame')
        self.anchor = cfg.get('anchor_frame')
        self.odom = param('odom_frame', 'odom')
        self.camera = param('camera_init_frame', 'camera_init')
        self.lidar_body = param('lidar_body_frame', 'body')
        self.sensor = param('sensor_frame', 'lidar_imu')
        frames = (self.root, self.anchor, self.odom, self.camera, self.lidar_body, self.sensor)
        if not all(isinstance(frame, str) and frame.strip() for frame in frames):
            raise ValueError('Expected root_frame, anchor_frame and nonempty TF frame names')
        self.feet = cfg.get('feet')
        if not isinstance(self.feet, list) or not self.feet:
            raise ValueError('Missing foot contacts')
        for foot in self.feet:
            points = np.array(foot['contact_points'], dtype=float)
            if (not isinstance(foot.get('frame'), str) or not foot['frame'].strip()
                    or points.ndim != 2 or points.shape[1] != 3
                    or not len(points) or not np.isfinite(points).all()
                    or not 0 <= foot['radius'] < np.inf):
                raise ValueError('Invalid contact geometry')
        self.enabled = param('auto_init_on_startup', False)
        if not isinstance(self.enabled, bool):
            raise ValueError('auto_init_on_startup must be a boolean')
        self.velocity = Velocity(param('velocity_tau_s', 0.05), param('max_dt_s', 0.3))
        self.tf = StampedTF(self)
        self.static = StaticTransformBroadcaster(self)
        self.dynamic = TransformBroadcaster(self)
        self.odom_camera = None
        self.samples = deque()
        self.pending = None
        self.clear_map = self.create_client(
            Trigger, param('clear_map_service', '/legged_elevation/clear_map'))
        self.reset_pub = self.create_publisher(Empty, '~/odom_reset', 1)
        self.create_service(Trigger, '~/reset_odom', self.reset)
        self.odom_pub = self.create_publisher(Odometry, param('odom_topic', '/odom'), 10)
        self.anchor_pub = self.create_publisher(
            PoseStamped, param('anchor_pose_topic', '/anchor_pose'), 10)
        imu_topic = self.declare_parameter('imu_topic', '').value
        if not imu_topic:
            raise ValueError('Missing imu_topic from the sensor profile')
        self.create_subscription(Imu, imu_topic, self.imu, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, param('fast_lio_odom_topic', '/Odometry'), self.odometry, 10)

        self.pose_lock = Lock()
        self.propagate = param('enable_imu_propagation', False)
        if self.propagate:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.propagated_pub = self.create_publisher(
                PoseStamped, param('propagated_pose_topic', '/anchor_pose_propagated'), qos)
            self.create_subscription(
                Odometry, param('imu_odom_topic', '/fast_lio/imu_odometry'), self.propagated,
                qos, callback_group=MutuallyExclusiveCallbackGroup())

    def propagated(self, msg):
        if msg.header.frame_id != self.camera or msg.child_frame_id != self.lidar_body:
            return
        t = timestamp_ns(msg)
        with self.pose_lock:
            if self.odom_camera is None or t <= self.last_pose_ns:
                return
            try:
                sensor = matrix(msg.pose.pose.position, msg.pose.pose.orientation)
            except ValueError:
                return
            anchor = self.odom_camera @ sensor @ self.sensor_anchor
            out = PoseStamped()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = self.odom
            set_pose(out.pose.position, out.pose.orientation, anchor)
            self.propagated_pub.publish(out)
            self.last_pose_ns = t

    def reset(self, request, response):
        if self.pending is not None:
            response.message = 'Map reset pending'
            return response
        self.reset_pub.publish(Empty())
        self.velocity.clear()
        with self.pose_lock:
            self.odom_camera = None
        self.samples.clear()
        self.enabled = True
        if self.clear_map.service_is_ready():
            self.pending = self.clear_map.call_async(Trigger.Request())
        response.success = True
        response.message = 'Reset requested. Keep stationary until /odom resumes.'
        return response

    def imu(self, msg):
        if not self.enabled or self.odom_camera is not None:
            return
        if self.pending is not None:
            if not self.pending.done():
                return
            future, self.pending = self.pending, None
            if future.exception() or not future.result().success:
                self.enabled = False
                self.get_logger().error('Map reset failed, retry reset_odom')
                return
        t = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        if self.samples and not 0 < t - self.samples[-1][0] < 100000000:
            self.samples.clear()
        if t > 0:
            self.samples.append((t, xyz(msg.linear_acceleration), xyz(msg.angular_velocity)))
        while self.samples and t - self.samples[0][0] > 550000000:
            self.samples.popleft()

    def gravity(self, stamp):
        if (not self.samples or self.samples[-1][0] - self.samples[0][0] < 500000000
                or abs(stamp.nanoseconds - self.samples[-1][0]) > 200000000):
            return None
        _, acc, gyro = zip(*self.samples)
        mean = np.mean(acc, axis=0)
        # Relative spread works for drivers reporting either g or m/s².
        if (np.linalg.norm(np.mean(gyro, axis=0)) < 0.05
                and np.linalg.norm(np.std(acc, axis=0)) < 0.03 * np.linalg.norm(mean)):
            return mean
        return None

    def initialize(self, stamp, camera_sensor, root_sensor, gravity):
        contacts, radii = [], []
        for foot in self.feet:
            root_foot = self.tf.lookup(self.root, foot['frame'], stamp)
            points = np.array(foot['contact_points'])
            contacts.extend(points @ root_foot[:3, :3].T + root_foot[:3, 3])
            radii.extend([foot['radius']] * len(points))
        if self.propagate:
            static = self.tf.buffer.lookup_transform(self.sensor, self.anchor, rclpy.time.Time())
            if timestamp_ns(static) != 0:
                raise ValueError('Propagation requires a rigid anchor to sensor transform')
            self.sensor_anchor = matrix(static.transform.translation, static.transform.rotation)
        with self.pose_lock:
            self.last_pose_ns = stamp.nanoseconds
            self.odom_camera = ground_transform(
                camera_sensor, root_sensor, gravity, contacts, radii)
        self.static.sendTransform(transform(
            self.odom, self.camera, stamp.to_msg(), self.odom_camera))
        self.samples.clear()

    def odometry(self, msg):
        if not self.enabled or self.pending is not None:
            return
        try:
            if msg.header.frame_id != self.camera or msg.child_frame_id != self.lidar_body:
                raise ValueError(f'Expected {self.camera} -> {self.lidar_body}')
            stamp = timestamp(msg.header)
            if self.odom_camera is None:
                gravity = self.gravity(stamp)
                if gravity is None:
                    return
            root_sensor = self.tf.lookup(self.root, self.sensor, stamp)
            root_anchor = self.tf.lookup(self.root, self.anchor, stamp)
            camera_sensor = matrix(msg.pose.pose.position, msg.pose.pose.orientation)
            if self.odom_camera is None:
                self.initialize(stamp, camera_sensor, root_sensor, gravity)
        except (TransformException, ValueError) as exc:
            delay = self.get_clock().now().nanoseconds - timestamp_ns(msg)
            self.get_logger().warning(
                f'Dropped odometry (age {delay * 1e-6:.1f} ms): {exc}', throttle_duration_sec=2.)
            return
        root = self.odom_camera @ camera_sensor @ np.linalg.inv(root_sensor)
        velocity = self.velocity.update(stamp.nanoseconds, root)
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.odom
        out.child_frame_id = self.root
        set_pose(out.pose.pose.position, out.pose.pose.orientation, root)
        linear = out.twist.twist.linear
        linear.x, linear.y, linear.z = velocity.tolist()
        anchor = PoseStamped(header=out.header)
        set_pose(anchor.pose.position, anchor.pose.orientation, root @ root_anchor)
        self.dynamic.sendTransform(transform(self.odom, self.root, msg.header.stamp, root))
        self.odom_pub.publish(out)
        self.anchor_pub.publish(anchor)


def timestamp_ns(msg):
    return rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds


def main():
    rclpy.init()
    node = RobotOdomBridge()
    threads = node.declare_parameter('executor_threads', 3).value
    executor = (SingleThreadedExecutor() if threads == 1 else
                MultiThreadedExecutor(num_threads=threads))
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError:
        # A subscription can be taken while SIGINT invalidates the ROS context.
        if rclpy.ok():
            raise
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
