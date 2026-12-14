"""Conversions and timestamped TF lookups shared by perception nodes."""

import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformListener


def xyz(point):
    return np.array([point.x, point.y, point.z])


def matrix(position, q):
    value = np.eye(4)
    value[:3, 3] = xyz(position)
    if not np.isfinite(value).all():
        raise ValueError('Invalid translation')
    value[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    return value


def set_pose(position, q, value):
    position.x, position.y, position.z = value[:3, 3].tolist()
    q.x, q.y, q.z, q.w = Rotation.from_matrix(value[:3, :3]).as_quat().tolist()


class StampedTF:

    def __init__(self, node):
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)

    def lookup(self, target, source, stamp, timeout=.020):
        if stamp.nanoseconds <= 0:
            raise ValueError('TF requires a nonzero measurement time')
        if target == source:
            return np.eye(4)
        tf = self.buffer.lookup_transform(
            target, source, stamp, timeout=Duration(seconds=timeout)).transform
        return matrix(tf.translation, tf.rotation)


def timestamp(header):
    stamp = Time.from_msg(header.stamp)
    if stamp.nanoseconds <= 0:
        raise ValueError('Invalid measurement time')
    return stamp
