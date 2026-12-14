"""Adapt the pinned elevation_mapping_cupy_core to ascending odom [y, x]."""

from pathlib import Path

from elevation_mapping_cupy.elevation_mapping import ElevationMap
from elevation_mapping_cupy.parameter import Parameter
import numpy as np


class RollingMap:

    def __init__(self, resolution=.05, map_length=8., enable_visibility_cleanup=True):
        if not 0 < resolution < np.inf or not 0 < map_length < np.inf:
            raise ValueError('map_resolution and map_length must be finite and positive')
        param = Parameter()
        param.resolution = resolution
        param.map_length = map_length
        param.weight_file = ''
        param.subscriber_cfg = {}
        param.additional_layers = []
        param.plugin_config_file = str(Path(__file__).with_name('inpaint.yaml'))
        param.enable_visibility_cleanup = enable_visibility_cleanup
        param.update()
        self.map = ElevationMap(param)
        self.resolution = param.resolution

    def layer(self, name):
        raw = self.map.get_map_with_name_ref(name, return_cupy=True)
        return raw.get()[::-1, ::-1].T

    def integrate(self, points, pose, anchor):
        self.map.move_to(anchor[:3, 3].copy(), anchor[:3, :3].copy())
        self.map.input_pointcloud(np.ascontiguousarray(points, dtype=np.float32),
                                  ['x', 'y', 'z'], pose[:3, :3].copy(),
                                  pose[:3, 3].copy(), 0., 0.)
