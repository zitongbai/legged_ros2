"""Exercise node configuration without loading the GPU backend."""

import sys
from types import SimpleNamespace
from unittest.mock import Mock

from legged_elevation.node import ElevationNode, filter_points
import numpy as np
import pytest
import rclpy
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header


@pytest.fixture
def backend(monkeypatch):
    factory = Mock()
    monkeypatch.setitem(sys.modules, 'legged_elevation.gpu_map',
                        SimpleNamespace(RollingMap=factory))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    yield factory
    rclpy.try_shutdown()


@pytest.mark.parametrize('parameters, expected', [
    ([], 'frame_id'),
    (['frame_id:=scan'], 'body_frame'),
    (['frame_id:=scan', 'body_frame:=mount', 'body_boxes:=[0.0, 1.0]'], 'body_boxes'),
    (['frame_id:=scan', 'body_frame:=mount',
      'body_boxes:=[0.0, 0.0, 0.0, 1.0, -1.0, 1.0]'], 'body_boxes'),
])
def test_bad_configuration(backend, parameters, expected):
    rclpy.init(args=['--ros-args'] + [arg for value in parameters for arg in ('-p', value)])
    with pytest.raises(ValueError, match=expected):
        ElevationNode()
    backend.assert_not_called()


def test_custom_configuration(backend):
    rclpy.init(args=['--ros-args', '-p', 'frame_id:=scan', '-p', 'body_frame:=mount',
                     '-p', 'map_length:=6.0', '-p', 'map_resolution:=0.04',
                     '-p', 'enable_visibility_cleanup:=false', '-p', 'output_topic:=/custom_scan'])
    node = ElevationNode()
    try:
        backend.assert_called_once_with(.04, 6., False)
        assert node.publisher.topic_name == '/custom_scan'
        assert node.valid_ratio_pub.topic_name == '/legged_elevation/valid_ratio'
        assert node.boxes.shape == (0, 2, 3)
        cloud = create_cloud_xyz32(Header(), [[0., 0., 0.], [np.nan, 0., 1.]])
        np.testing.assert_equal(filter_points(cloud, None, node.boxes), [[0., 0., 0.]])
    finally:
        node.destroy_node()


@pytest.mark.parametrize('observed_rows, accepted', [(14, False), (15, True)])
def test_coverage_before_rejection(backend, observed_rows, accepted):
    rclpy.init(args=['--ros-args', '-p', 'frame_id:=scan', '-p', 'body_frame:=mount',
                     '-p', 'center_offset_xy:=[1.0, 0.0]'])
    node = ElevationNode()
    try:
        node.tf.lookup = Mock(return_value=np.eye(4))
        node.publisher = Mock()
        node.valid_ratio_pub = Mock()
        grid = node.grid
        grid.resolution = .1
        grid.map.center_cpu = np.array([1., 0., 0.])
        grid.map.new_map = np.ones((3, 3, 3))
        valid = np.zeros((21, 33))
        valid[:observed_rows] = 1.
        grid.layer.side_effect = {'inpaint': np.ones_like(valid), 'is_valid': valid}.__getitem__
        node.pending = Mock()
        node.pending.cancelled.return_value = False
        node.fuse(node.pending, None, create_cloud_xyz32(Header(), [[0., 0., 0.]]))
        node.valid_ratio_pub.publish.assert_called_once()
        assert node.valid_ratio_pub.publish.call_args.args[0].data == pytest.approx(observed_rows / 21)
        assert node.publisher.publish.call_count == int(accepted)
        if accepted:
            assert node.publisher.publish.call_args.args[0].offset_x == 1.
    finally:
        node.destroy_node()


@pytest.mark.parametrize('rate, count', [(100., 10), (200., 20)])
def test_on_pose(backend, rate, count):
    from geometry_msgs.msg import PoseStamped
    from std_srvs.srv import Trigger

    rclpy.init(args=['--ros-args', '-p', 'frame_id:=scan', '-p', 'body_frame:=mount',
                     '-p', 'sampling_mode:=on_pose', '-p', f'max_sample_rate_hz:={rate}'])
    node = ElevationNode()
    try:
        node.tf.lookup = Mock(return_value=np.eye(4))
        node.publisher = Mock()
        node.grid.resolution = .1
        node.grid.map.center_cpu = np.zeros(3)
        node.grid.map.new_map = np.ones((3, 3, 3))
        node.grid.layer.return_value = np.ones((21, 33))
        node.pending = Mock()
        node.pending.cancelled.return_value = False
        stamp = rclpy.time.Time(seconds=1)
        node.fuse(node.pending, stamp, create_cloud_xyz32(Header(), [[0., 0., 0.]]))
        assert not node.publisher.publish.called
        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        for ms in [-1, *range(0, 100, 5), 90, 251]:
            pose.header.stamp = rclpy.time.Time(nanoseconds=10**9 + ms*10**6).to_msg()
            node.on_pose(pose)
        assert node.publisher.publish.call_count == count
        out = node.publisher.publish.call_args.args[0]
        assert out.measurement_stamp == stamp.to_msg()
        assert out.header.stamp.nanosec == (100 - 1000 / rate) * 10**6
        assert len(out.data) == 693
        node.clear_map(None, Trigger.Response())
        pose.header.stamp = stamp.to_msg()
        node.on_pose(pose)
        assert node.publisher.publish.call_count == count
    finally:
        node.destroy_node()
