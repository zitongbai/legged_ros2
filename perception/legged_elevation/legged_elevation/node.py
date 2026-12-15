"""Fuse each accepted body scan once and publish a co-timed policy window."""

from legged_elevation.height_scan_sampler import HeightScanSampler
from legged_mapping.stamped_tf import StampedTF, timestamp
from legged_msgs.msg import HeightScan
import numpy as np
import rclpy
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

        # Check robot-specific parameters before loading the optional CUDA stack.
        from legged_elevation.gpu_map import RollingMap
        self.grid = RollingMap(param('map_resolution', .05), param('map_length', 8.),
                               param('enable_visibility_cleanup', True))
        self.last = 0
        self.pending = None
        self.tf = StampedTF(self)
        self.publisher = self.create_publisher(
            HeightScan, param('output_topic', '/height_scan'), 1)
        self.valid_ratio_pub = self.create_publisher(Float32, '~/valid_ratio', 1)
        self.debug = None
        if param('publish_debug_cloud', False):
            self.debug = self.create_publisher(PointCloud2, '~/debug_cloud', 1)
        self.create_service(Trigger, '~/clear_map', self.clear_map)
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            PointCloud2, param('cloud_topic', '/cloud_registered_body'), self.on_scan, qos)

    def clear_map(self, request, response):
        if self.pending is not None:
            self.pending.cancel()
            self.pending = None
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
        self.pending.add_done_callback(lambda future: self.fuse(future, stamp, msg))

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
            data = self.sampler.sample(
                self.grid.layer('inpaint'), self.grid.map.center_cpu[:2],
                self.grid.resolution, anchor, valid=self.grid.layer('is_valid'),
                report_valid_ratio=self.publish_valid_ratio)
        except (TransformException, ValueError) as exc:
            self.get_logger().warning(f'Dropped scan: {exc}', throttle_duration_sec=2.)
            return

        out = HeightScan()
        out.header = Header(stamp=msg.header.stamp, frame_id=self.sampler.frame_id)
        out.measurement_stamp = msg.header.stamp
        out.resolution = self.sampler.resolution
        out.offset_x, out.offset_y = self.sampler.offset.tolist()
        out.size_y, out.size_x = data.shape
        out.ordering = 'xy'
        out.data = data.ravel().tolist()
        self.publisher.publish(out)
        if self.debug:
            xyz = self.sampler.back_project(anchor, out.data)
            header = Header(stamp=msg.header.stamp, frame_id=self.odom)
            self.debug.publish(point_cloud2.create_cloud_xyz32(header, xyz.astype(np.float32)))


def main():
    rclpy.init()
    node = ElevationNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
