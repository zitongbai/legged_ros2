"""Gravity-aligned initialization and body velocity in SI units."""

import numpy as np


def unit(vector):
    norm = np.linalg.norm(vector)
    if not np.isfinite(norm) or norm < 1e-6:
        raise ValueError('Undefined gravity or forward direction')
    return vector / norm


def ground_transform(camera_sensor, root_sensor, acceleration, contacts, radii):
    """Return odom <- camera using contact sphere centers expressed in root."""
    camera_root = camera_sensor @ np.linalg.inv(root_sensor)
    z = unit(camera_sensor[:3, :3] @ acceleration)
    forward = camera_root[:3, 0]
    x = unit(forward - z * (z @ forward))
    points = np.asarray(contacts) @ camera_root[:3, :3].T + camera_root[:3, 3]
    center = points.mean(axis=0)
    floor = np.min(points @ z - radii)
    origin = center + z * (floor - center @ z)
    transform = np.eye(4)
    transform[:3, :3] = np.stack([x, np.cross(z, x), z])
    transform[:3, 3] = -transform[:3, :3] @ origin
    return transform


class Velocity:
    """Differentiate corrected root translations, restarting at discontinuities."""

    def __init__(self, tau, max_dt):
        if not (0 <= tau < np.inf and 0 < max_dt < np.inf):
            raise ValueError('Invalid velocity filter settings')
        self.tau = tau
        self.max_dt = max_dt
        self.clear()

    def clear(self):
        self.last = None
        self.value = np.zeros(3)

    def update(self, stamp_ns, pose):
        if self.last is not None:
            dt = (stamp_ns - self.last[0]) * 1e-9
            if 0 < dt <= self.max_dt:
                body = pose[:3, :3].T @ (pose[:3, 3] - self.last[1]) / dt
                self.value += dt / (self.tau + dt) * (body - self.value)
            else:
                self.clear()
        self.last = stamp_ns, pose[:3, 3].copy()
        return self.value.copy()
