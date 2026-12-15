"""Closed-interval, yaw-only policy grid. All lengths in metres."""

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates


class HeightScanSampler:

    def __init__(self, frame_id, alignment='yaw', size_xy=(3.2, 2.0),
                 center_offset_xy=(0., 0.), resolution=.1, max_invalid_ratio=.30):
        size = np.asarray(size_xy, dtype=float)
        offset = np.asarray(center_offset_xy, dtype=float)
        if not frame_id.strip() or alignment != 'yaw':
            raise ValueError('Expected frame_id and yaw alignment')
        if (size.shape != (2,) or offset.shape != (2,) or not np.isfinite(offset).all()
                or not np.isfinite(size).all() or not (size > 0).all()
                or not 0 < resolution < np.inf or not 0 <= max_invalid_ratio < 1):
            raise ValueError('Invalid scan geometry or invalid-cell threshold')
        intervals = size / resolution
        counts = np.rint(intervals)
        if np.any(counts < 1) or not np.all(np.abs(intervals - counts) < 1e-6):
            raise ValueError('size_xy must be integer multiples of resolution')
        self.frame_id = frame_id
        self.resolution = resolution
        self.offset = offset
        self.max_invalid_ratio = max_invalid_ratio
        # Integer interval counts avoid floating-point ceil adding a spurious column.
        self.x, self.y = np.meshgrid(*[
            start + resolution * np.arange(int(count) + 1)
            for start, count in zip(offset - size / 2, counts)])

    def coordinates(self, pose):
        """Project via the heading of the sensor X axis in odom."""
        yaw = np.arctan2(pose[1, 0], pose[0, 0])
        c, s = np.cos(yaw), np.sin(yaw)
        return (pose[0, 3] + c * self.x - s * self.y,
                pose[1, 3] + s * self.x + c * self.y)

    def sample(self, height, center_xy, spacing, pose, valid=None, *, report_valid_ratio=None):
        """Sample ascending [y,x] cell centers, with absolute world Z values."""
        x, y = self.coordinates(pose)
        rows = (y - center_xy[1]) / spacing + (height.shape[0] - 1) / 2
        cols = (x - center_xy[0]) / spacing + (height.shape[1] - 1) / 2
        ground = map_coordinates(height, (rows, cols), order=1, mode='constant',
                                 cval=np.nan, output=np.float64)
        data = np.ascontiguousarray(pose[2, 3] - ground, dtype=np.float32)
        invalid = ~np.isfinite(data)
        if valid is not None:
            valid = np.asarray(valid, dtype=np.float64)
            if valid.shape != height.shape:
                raise ValueError('Valid mask shape must match height grid')
            observed = map_coordinates(valid, (rows, cols), order=0, mode='constant',
                                       cval=0.0, output=np.float64) > 0.5
            ratio = float((invalid | ~observed).mean())
        else:
            ratio = float(invalid.mean())
        if report_valid_ratio is not None:
            report_valid_ratio(1.0 - ratio)
        if ratio > self.max_invalid_ratio:
            raise ValueError(f'Invalid height fraction {ratio:.1%}')
        if invalid.any():
            nearest = distance_transform_edt(invalid, return_distances=False, return_indices=True)
            data[invalid] = data[tuple(nearest[:, invalid])]
        return data

    def back_project(self, pose, data):
        x, y = self.coordinates(pose)
        return np.column_stack((x.ravel(), y.ravel(), pose[2, 3] - np.ravel(data)))
