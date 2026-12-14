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
        assert node.boxes.shape == (0, 2, 3)
        cloud = create_cloud_xyz32(Header(), [[0., 0., 0.], [np.nan, 0., 1.]])
        np.testing.assert_equal(filter_points(cloud, None, node.boxes), [[0., 0., 0.]])
    finally:
        node.destroy_node()
