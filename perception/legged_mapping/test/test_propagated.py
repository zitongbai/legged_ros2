"""Check that propagated poses need no dynamic joint TF."""

from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

from legged_mapping.robot_odom_bridge import RobotOdomBridge
from nav_msgs.msg import Odometry
import numpy as np


def test_propagated():
    node = SimpleNamespace(camera='world', lidar_body='sensor', odom='odom', pose_lock=Lock(),
                           odom_camera=np.eye(4), sensor_anchor=np.eye(4), last_pose_ns=1,
                           propagated_pub=Mock())
    node.sensor_anchor[0, 3] = -0.5
    msg = Odometry(child_frame_id='sensor')
    msg.header.frame_id = 'world'
    msg.pose.pose.position.x = 2.
    for t in [1, 2, 2]:
        msg.header.stamp.nanosec = t
        RobotOdomBridge.propagated(node, msg)
    node.odom_camera = None
    msg.header.stamp.nanosec = 3
    RobotOdomBridge.propagated(node, msg)
    node.propagated_pub.publish.assert_called_once()
    assert node.propagated_pub.publish.call_args.args[0].pose.position.x == 1.5
