"""Synthetic foot contacts, inverted IMU and body velocity tests."""

from legged_mapping.ground_frame import ground_transform, Velocity
import numpy as np
from scipy.spatial.transform import Rotation


def test_inverted():
    sensor = np.diag([1., -1., -1., 1.])
    result = ground_transform(np.eye(4), sensor, [0, 0, -9.81],
                              [[0, 1, -.7], [0, -1, -.8]], [.01, .02])
    root = result @ sensor
    np.testing.assert_allclose(root[:3, :3], np.eye(3))
    np.testing.assert_allclose(root[:3, 3], [0, 0, .82])


def test_slope():
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler('zyx', [.4, .22, .1]).as_matrix()
    pose[:3, 3] = [12, 4, 2]
    feet = np.array([[-.3, .1, -.8], [.3, -.1, -.8]])
    aligned = ground_transform(pose, np.eye(4), pose[2, :3], feet, [.005, .005]) @ pose
    contacts = feet @ aligned[:3, :3].T + aligned[:3, 3]
    np.testing.assert_allclose(contacts[:, :2].mean(axis=0), 0., atol=1e-10)
    np.testing.assert_allclose(contacts[:, 2].min(), .005)
    np.testing.assert_allclose(aligned[1, 0], 0., atol=1e-10)
    np.testing.assert_allclose(aligned[2, :3], pose[2, :3])


def test_velocity():
    v = Velocity(.1, .3)
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler('z', 90, degrees=True).as_matrix()
    assert not v.update(0, pose).any()
    pose[1, 3] = .2
    np.testing.assert_allclose(v.update(100000000, pose), [1, 0, 0], atol=1e-10)
    assert not v.update(100000000, pose).any()
    assert not v.update(0, pose).any()
    assert not v.update(500000000, pose).any()
    v.clear()
    assert not v.update(600000000, pose).any()
