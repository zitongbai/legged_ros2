"""Independent checks of the canonical terrain tensor and projected points."""

from legged_elevation.height_scan_sampler import HeightScanSampler
import numpy as np
import pytest
from scipy.spatial.transform import Rotation


def check(surface, angles=(0, 0, 0), offset=0., center=(0., 0.)):
    pose = np.eye(4)
    pose[:3, 3] = [.05, -.05, .8282]
    pose[:3, :3] = Rotation.from_euler('xyz', angles, degrees=True).as_matrix()
    grid = np.arange(160) * .05 - 3.975
    layer = surface(*np.meshgrid(grid + center[0], grid + center[1]))
    sampler = HeightScanSampler('sensor', center_offset_xy=[offset, 0.])
    scan = sampler.sample(layer, center, .05, pose)
    assert scan.shape == (21, 33) and scan.flags.c_contiguous
    x, y = np.meshgrid(np.linspace(-1.6, 1.6, 33) + offset, np.linspace(-1, 1, 21))
    if angles[2] == 90:
        x, y = -y, x
    x += .05
    y -= .05
    z = surface(x, y)
    np.testing.assert_allclose(scan, .8282 - z, atol=1e-5, rtol=0)
    np.testing.assert_allclose(sampler.back_project(pose, scan.ravel()),
                               np.stack([x, y, z], -1).reshape(-1, 3), atol=1e-5, rtol=0)


def test_flat():
    check(lambda x, y: x * 0)


def test_x():
    check(lambda x, y: .25 * x)


def test_y():
    check(lambda x, y: -.4 * y)


def test_asymmetric_step():
    check(lambda x, y: .2 * ((x > .4) & (y < -.2)))


def test_yaw():
    check(lambda x, y: .1 * x - .2 * y, (0, 0, 90))


def test_tilt():
    check(lambda x, y: .1 * x - .2 * y, (30, 20, 0))


def test_evolution():
    check(lambda x, y: .3 * x, offset=1.)


def test_rolling():
    check(lambda x, y: .2 * x + .3 * y, center=(.7, -.45))


def test_invalid():
    with pytest.raises(ValueError):
        HeightScanSampler('sensor', size_xy=(1., 1.05))
    sampler = HeightScanSampler('sensor')
    height = np.full((160, 160), -1.)
    height[80, 80] = np.nan
    np.testing.assert_equal(sampler.sample(height, [0, 0], .05, np.eye(4)), 1.)
    height[:] = np.nan
    with pytest.raises(ValueError):
        sampler.sample(height, [0, 0], .05, np.eye(4))


def test_valid_mask_coverage():
    sampler = HeightScanSampler('sensor', max_invalid_ratio=.30)
    inpainted = np.full((160, 160), -1.)
    # Finite inpainted map with sparse true observations must be rejected.
    sparse_valid = np.zeros((160, 160), dtype=np.float32)
    sparse_valid[80, 80] = 1.
    with pytest.raises(ValueError):
        sampler.sample(inpainted, [0, 0], .05, np.eye(4), valid=sparse_valid)
    # Mostly observed window should pass and use the inpainted heights.
    mostly_valid = np.ones((160, 160), dtype=np.float32)
    mostly_valid[80, 80] = 0.
    np.testing.assert_equal(
        sampler.sample(inpainted, [0, 0], .05, np.eye(4), valid=mostly_valid), 1.)
