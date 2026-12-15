"""Fuse each accepted body scan once and publish a co-timed policy window."""

from dataclasses import dataclass
from threading import Lock

from geometry_msgs.msg import PoseStamped
from legged_elevation.height_scan_sampler import HeightScanSampler
from legged_mapping.stamped_tf import matrix, StampedTF, timestamp
from legged_msgs.msg import HeightScan
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32, Header
from std_srvs.srv import Trigger
from tf2_ros import TransformException


def filter_points(cloud, body_sensor, boxes):
    fields = point_cloud2.read_points(cloud, field_names=['x', 'y', 'z'])
    points = np.column_stack([fields[key] for key in ('x', 'y', 'z')])
    keep = np.isfinite(points).all(axis=1)
    if not len(boxes):
        return points[keep]
    body = points @ body_sensor[:3, :3].T + body_sensor[:3, 3]
    for lower, upper in boxes:
        keep &= ~np.all((body >= lower) & (body <= upper), axis=1)
    return points[keep]


@dataclass(frozen=True)
class Snapshot:
    stamp: rclpy.time.Time
    height: np.ndarray
    valid: np.ndarray
    center: np.ndarray


class ElevationNode(Node):

    def __init__(self):
        super().__init__('legged_elevation')

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.sampler = HeightScanSampler(
            param('frame_id', ''), param('alignment', 'yaw'),
            param('size_xy', [3.2, 2.]), param('center_offset_xy', [0., 0.]),
            param('resolution', .1), param('max_invalid_ratio', .30))
        self.body = param('body_frame', '')
        self.sensor = param('sensor_frame', 'lidar_imu')
        self.odom = param('odom_frame', 'odom')
        self.cloud_frames = param('accepted_cloud_frames', ['body', 'lidar_imu'])
        if not all(name.strip() for name in (self.body, self.sensor, self.odom)):
            raise ValueError('body_frame, sensor_frame and odom_frame must be nonempty')
        if not self.cloud_frames or not all(name.strip() for name in self.cloud_frames):
            raise ValueError('Expected nonempty accepted_cloud_frames')
        values = param('body_boxes', Parameter.Type.DOUBLE_ARRAY) or []
        if len(values) % 6:
            raise ValueError('body_boxes requires six coordinates per box')
        self.boxes = np.asarray(values, dtype=float).reshape(-1, 2, 3)
        if (not np.isfinite(self.boxes).all()
                or not (self.boxes[:, 0] < self.boxes[:, 1]).all()):
            raise ValueError('Invalid body_boxes bounds')

        self.mode = param('sampling_mode', 'on_scan')
        if self.mode not in ('on_scan', 'on_pose'):
            raise ValueError('Unknown sampling_mode')
        rate = param('max_sample_rate_hz', 100.)
        age = param('max_map_age_s', .25)
        debug_rate = param('debug_rate_hz', 10.)
        if not all(0 < x < np.inf for x in (rate, age, debug_rate)):
            raise ValueError('Invalid sampling limits')
        self.period = round(1e9 / rate)
        self.debug_period = round(1e9 / debug_rate)
        self.max_age = round(1e9 * age)
        self.lock = Lock()
        self.snapshot = None
        self.last_pose = self.next_pose = self.next_debug = 0
        self.ready = self.create_guard_condition(self.fuse_ready)

        # Check robot-specific parameters before loading the optional CUDA stack.
        from legged_elevation.gpu_map import RollingMap
        self.grid = RollingMap(param('map_resolution', .05), param('map_length', 8.),
                               param('enable_visibility_cleanup', True))
        self.last = 0
        self.pending = None
        self.tf = StampedTF(self)

        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        self.valid_ratio_pub = self.create_publisher(
            Float32, '~/valid_ratio', qos if self.mode == 'on_pose' else 1)
        self.debug = None
        if param('publish_debug_cloud', False):
            self.debug = self.create_publisher(PointCloud2, '~/debug_cloud', 1)
        self.create_service(Trigger, '~/clear_map', self.clear_map)
        self.publisher = self.create_publisher(
            HeightScan, param('output_topic', '/height_scan'),
            qos if self.mode == 'on_pose' else 1)
        if self.mode == 'on_pose':
            self.create_subscription(
                PoseStamped, param('pose_topic', '/anchor_pose_propagated'), self.on_pose, qos,
                callback_group=MutuallyExclusiveCallbackGroup())
        self.create_subscription(
            PointCloud2, param('cloud_topic', '/cloud_registered_body'), self.on_scan, qos)

    def clear_map(self, request, response):
        if self.pending is not None:
            self.pending.cancel()
            self.pending = None
        with self.lock:
            self.snapshot = None
            self.last_pose = self.next_pose = self.next_debug = 0
        self.grid.map.clear()
        self.last = 0
        response.success = True
        return response

    def on_scan(self, msg):
        try:
            stamp = timestamp(msg.header)
            if msg.header.frame_id not in self.cloud_frames:
                raise ValueError(f'Unexpected cloud frame {msg.header.frame_id!r}')
            if stamp.nanoseconds <= self.last:
                raise ValueError('Non-increasing scan time')
        except ValueError as exc:
            self.get_logger().warning(f'Dropped scan: {exc}', throttle_duration_sec=2.)
            return
        # FAST-LIO publishes pose and cloud together. Keep just the latest cloud
        # until the bridge has published TF at exactly this measurement time.
        if self.pending is not None:
            self.pending.cancel()
        self.last = stamp.nanoseconds
        self.pending = self.tf.buffer.wait_for_transform_async(self.odom, self.sensor, stamp)
        self.scan = stamp, msg
        # Dispatch into the same callback group as clear_map and on_scan.
        self.pending.add_done_callback(lambda _: self.ready.trigger())

    def fuse_ready(self):
        if self.pending is not None and self.pending.done():
            self.fuse(self.pending, *self.scan)

    def publish_valid_ratio(self, ratio):
        self.valid_ratio_pub.publish(Float32(data=ratio))

    def fuse(self, future, stamp, msg):
        if future.cancelled() or future is not self.pending:
            return
        self.pending = None
        try:
            future.result()
            sensor = self.tf.lookup(self.odom, self.sensor, stamp, timeout=0.)
            anchor = self.tf.lookup(self.odom, self.sampler.frame_id, stamp, timeout=0.)
            body_sensor = None
            if len(self.boxes):
                body_sensor = self.tf.lookup(self.body, self.sensor, stamp, timeout=0.)
            points = filter_points(msg, body_sensor, self.boxes)
            if not len(points):
                raise ValueError('Empty cloud after filtering')
            self.grid.integrate(points, sensor, anchor)
            # The inpaint plugin can return a finite empty map. Require fresh fusion.
            if not self.grid.map.new_map[2, 1:-1, 1:-1].any().item():
                raise ValueError('No points fused inside the map')
            snapshot = Snapshot(
                stamp or rclpy.time.Time.from_msg(msg.header.stamp), self.grid.layer('inpaint'),
                self.grid.layer('is_valid').astype(np.float64),
                self.grid.map.center_cpu[:2].copy())
            with self.lock:
                self.snapshot = snapshot
            if self.mode == 'on_scan':
                self.sample(snapshot, anchor, snapshot.stamp)
        except (TransformException, ValueError) as exc:
            self.get_logger().warning(f'Dropped scan: {exc}', throttle_duration_sec=2.)

    def on_pose(self, msg):
        if msg.header.frame_id != self.odom:
            return
        try:
            stamp = timestamp(msg.header)
            t = stamp.nanoseconds
            anchor = matrix(msg.pose.position, msg.pose.orientation)
            with self.lock:
                snapshot = self.snapshot
                if (snapshot is None or t <= self.last_pose or t < self.next_pose
                        or not 0 <= t - snapshot.stamp.nanoseconds <= self.max_age):
                    return
                self.last_pose = t
                # Preserve phase across jitter, without catching up after a long pause.
                if t - self.next_pose >= self.period:
                    self.next_pose = t
                self.next_pose += self.period
            self.sample(snapshot, anchor, stamp)
        except ValueError as exc:
            self.get_logger().warning(f'Dropped pose: {exc}', throttle_duration_sec=2.)

    def sample(self, snapshot, anchor, stamp):
        data = self.sampler.sample(
            snapshot.height, snapshot.center, self.grid.resolution, anchor,
            valid=snapshot.valid, report_valid_ratio=self.publish_valid_ratio)
        out = HeightScan()
        out.header = Header(stamp=stamp.to_msg(), frame_id=self.sampler.frame_id)
        out.measurement_stamp = snapshot.stamp.to_msg()
        out.resolution = self.sampler.resolution
        out.offset_x, out.offset_y = self.sampler.offset.tolist()
        out.size_y, out.size_x = data.shape
        out.ordering = 'xy'
        out.data.frombytes(data.tobytes())
        with self.lock:
            if snapshot is not self.snapshot:
                return
            self.publisher.publish(out)
            if not self.debug or stamp.nanoseconds < self.next_debug:
                return
            self.next_debug = stamp.nanoseconds + self.debug_period
        xyz = self.sampler.back_project(anchor, out.data)
        header = Header(stamp=stamp.to_msg(), frame_id=self.odom)
        self.debug.publish(point_cloud2.create_cloud_xyz32(header, xyz.astype(np.float32)))


def main():
    rclpy.init()
    node = ElevationNode()
    threads = node.declare_parameter('executor_threads', 2).value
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
