"""Run with the CUDA venv from the package directory."""

import cupy as cp
from legged_elevation.gpu_map import RollingMap
import numpy as np

print("NumPy", np.__version__, "CuPy", cp.__version__,
      "CUDA runtime", cp.cuda.runtime.runtimeGetVersion())
assert int(np.__version__.split(".")[0]) == 1
grid = RollingMap()
assert grid.map.traversability_filter is None
pose = np.eye(4)
pose[2, 3] = 1.25
points = np.array([[.525, -.225, -1.], [-.325, .825, -.75]])
grid.integrate(points, pose, pose)
for dx, dy, dz in [(0, 0, 0), (.20, -.15, .3)]:
    grid.map.move_to(pose[:3, 3] + [dx, dy, dz], np.eye(3))
    height = grid.layer('inpaint')
    valid = grid.layer('is_valid')
    if dx == 0:
        initial = height[valid > .5]
    else:
        np.testing.assert_allclose(height[valid > .5], initial, atol=1e-5)
    print(grid.map.center_cpu, height.shape, np.argwhere(valid > .5), height[valid > .5])
    assert height.shape == (160, 160)
    for x, y, z in points:
        c, r = np.floor(([x, y] - grid.map.center_cpu[:2]) / .05 + 80).astype(int)
        assert valid[r, c] > .5
        np.testing.assert_allclose(height[r, c], 1.25 + z, atol=.005)
grid.map.clear()
assert not grid.layer('is_valid').any()
