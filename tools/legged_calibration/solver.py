"""Estimate t_robot = t_lidar + dt and the rigid mount from two IMUs."""

import argparse
from copy import deepcopy
import json
from pathlib import Path

import numpy as np
from scipy import signal
from scipy.interpolate import interp1d
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import yaml


MODES = ('cad_prior', 'full', 'rotation_only')
ACC_UNITS = {'m_s2': 1., 'g': 9.80665}
SIGMA_ACC = .30
SIGMA_GYRO = .05
MAX_DELAY = .5
MIN_TRANSLATION_EIG = 10.
MAX_TRANSLATION_STD_MM = 25.
IDENTITY = dict(xyz=[0., 0., 0.], rpy=[0., 0., 0.])


def transform(pose, name):
    try:
        xyz, rpy = (np.asarray(pose[key], dtype=float) for key in ('xyz', 'rpy'))
        if xyz.shape != (3,) or rpy.shape != (3,) or not np.isfinite([xyz, rpy]).all():
            raise ValueError
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f'{name} requires finite xyz and rpy triples') from exc
    return Rotation.from_euler('xyz', rpy), xyz


def validate_cad(cad, data=None):
    """Match the recording to the mounting frame and reference IMU in the CAD file."""
    mount = cad.get('mount_frame') if isinstance(cad, dict) else None
    if not isinstance(mount, str) or not mount.strip():
        raise ValueError('CAD requires a nonempty mount_frame')
    reference = cad.get('reference_imu_frame')
    if 'reference_imu_frame' in cad and (not isinstance(reference, str) or not reference.strip()):
        raise ValueError('Invalid reference_imu_frame')
    source = cad.get('timestamp_source', 'header')
    if source not in ('header', 'reception_time'):
        raise ValueError('Invalid timestamp_source')
    if 'mount_to_reference_imu' in cad:
        transform(cad['mount_to_reference_imu'], 'mount_to_reference_imu')
    for key in ('robot_acc_unit', 'lidar_acc_unit'):
        if cad.get(key, 'm_s2') not in ('m_s2', 'g'):
            raise ValueError(f'Invalid {key}, expected m_s2 or g')
    if data is not None:
        # Pre-metadata gyro archives cannot supply frame IDs. Check every available ID.
        frames = data.get('frames')
        if reference and frames is not None and (not len(frames) or str(frames[0]) != reference):
            raise ValueError(f'Expected reference_imu_frame {reference}')
        if 'mount_frame' in data and str(data['mount_frame']) != mount:
            raise ValueError('Recording mount_frame mismatch')
        if ('timestamp_source' in cad and 'timestamp_source' in data
                and str(data['timestamp_source']) != source):
            raise ValueError('Recording timestamp_source mismatch')


def read_stream(data, cad, name, rotation_only):
    if rotation_only:
        samples = data.get(name + '_gyro')
        if samples is None:
            samples = data[name + '_imu'][:, :4]
        return np.asarray(samples, dtype=float)
    samples = np.array(data.get(name + '_imu', []), dtype=float, copy=True)
    if samples.ndim != 2 or samples.shape[1] != 7 or not len(samples):
        raise ValueError('Dual IMU acceleration required. Use rotation_only for old NPZ or --odom')
    key = name + '_acc_unit'
    unit = str(data.get(key, cad.get(key, 'm_s2')))
    if unit not in ACC_UNITS:
        raise ValueError(f'Invalid {key}, expected m_s2 or g')
    samples[:, 4:] *= ACC_UNITS[unit]
    median = np.median(np.linalg.norm(samples[:, 4:], axis=1))
    if not 7. <= median <= 13.:
        raise ValueError(f'Check {key} ({unit}): median acceleration {median:.3f} outside '
                         '[7, 13] m/s². Use raw specific force including gravity.')
    return samples


def prepare(streams):
    """Filter every channel on the same time grid, preserving the recorded clock offset."""
    stats = []
    periods = []
    for samples in streams:
        if len(samples) < 20 or not np.isfinite(samples).all():
            raise ValueError('Need at least 20 finite samples per sensor')
        intervals = np.diff(samples[:, 0])
        if np.any(intervals <= 0):
            raise ValueError('Sensor timestamps must be strictly increasing')
        period = np.median(intervals)
        periods.append(period)
        jitter = np.percentile(np.abs(intervals - period) * 1000, [50, 95, 99])
        stats.append(dict(period_ms=float(1000 * period), abs_jitter_ms_p50_p95_p99=jitter.tolist()))
    step = max(.005, *periods)
    start = max(s[0, 0] for s in streams)
    grid = np.arange(0., min(s[-1, 0] for s in streams) - start, step)
    if len(grid) < 20:
        raise ValueError('Insufficient overlapping samples in the same clock')
    sos = signal.butter(3, min(6., .35 / step), fs=1 / step, output='sos')
    filtered = []
    for samples in streams:
        uniform = interp1d(samples[:, 0] - start, samples[:, 1:], axis=0)(grid)
        filtered.append(signal.sosfiltfilt(sos, uniform, axis=0))
    return grid, filtered, step, stats


def fit_window(grid):
    """Keep all candidate time shifts inside the filtered overlap."""
    use = (grid >= MAX_DELAY) & (grid <= grid[-1] - MAX_DELAY)
    if np.count_nonzero(use) < 20:
        raise ValueError('Insufficient overlapping samples in the same clock')
    return use


def lever_jacobian(omega, step):
    """J = skew(alpha) + omega omega^T - ||omega||² I, expressed in the reference IMU."""
    alpha = np.gradient(omega, step, axis=0)
    skew = np.cross(alpha[:, None, :], np.eye(3)).transpose(0, 2, 1)
    outer = omega[:, :, None] * omega[:, None, :]
    return skew + outer - np.sum(omega**2, axis=1)[:, None, None] * np.eye(3)


def check_observability(jacobian, strict=False):
    # Eliminate constant accelerometer bias before measuring data-only information.
    centered = (jacobian - jacobian.mean(axis=0)).reshape(-1, 3)
    eig, axes = np.linalg.eigh(centered.T @ centered)
    valid = eig > max(1e-10, eig[-1] * 1e-12)
    variance = (axes[:, valid]**2 / eig[valid]).sum(axis=1)
    std = 1000 * SIGMA_ACC * np.sqrt(variance)
    std[(axes[:, ~valid]**2).sum(axis=1) > 1e-12] = np.inf
    observable = bool(eig[0] >= MIN_TRANSLATION_EIG and std.max() <= MAX_TRANSLATION_STD_MM)
    if strict and not observable:
        raise ValueError('平移激励不足（需多轴变速旋转）或改用 cad_prior 模式')
    return dict(translation_min_eig=max(0., float(eig[0])),
                translation_cond=float(eig[-1] / eig[0]) if valid.all() else None,
                translation_std_mm=[float(v) if np.isfinite(v) else None for v in std],
                translation_observable=observable)


def optimize(residual, initial, delay_index, scale):
    bounds = np.full(len(initial), np.inf)
    bounds[delay_index] = MAX_DELAY
    fit = least_squares(residual, initial, bounds=(-bounds, bounds),
                        loss='soft_l1', f_scale=scale)
    if not fit.success:
        raise ValueError(fit.message)
    return fit.x


def solve_rotation(t, target, lidar, step, fallback=None):
    centered = target - target.mean(0)
    singular = np.linalg.svd(centered, compute_uv=False)
    if singular[1] < .01 and fallback is None:
        raise ValueError('Excite multiple rotation axes')
    if singular[0] < .01:
        # Constant angular rate cannot identify the lag or rotation.
        bias = (target - fallback.apply(lidar(t))).mean(0)
        return np.r_[fallback.as_rotvec(), 0., bias], False
    a = np.linalg.norm(target, axis=1)
    b = np.linalg.norm(lidar(t), axis=1)
    corr = signal.correlate(a - a.mean(), b - b.mean())
    lag = signal.correlation_lags(len(t), len(t)) * step
    mask = np.abs(lag) <= MAX_DELAY
    dt = lag[mask][np.argmax(corr[mask])]
    source = lidar(t - dt)
    if singular[1] < .01:
        initial = fallback
    else:
        initial, _ = Rotation.align_vectors(centered, source - source.mean(0))

    def residual(x):
        return (Rotation.from_rotvec(x[:3]).apply(lidar(t - x[3])) + x[4:] - target).ravel()

    x = optimize(residual, np.r_[initial.as_rotvec(), dt, np.zeros(3)], 3, .03)
    return x, bool(singular[1] >= .01)


def solve_translation(jacobian, delta_force, prior, sigma):
    """Linear lever arm and relative accelerometer bias, with optional CAD rows."""
    eye = np.broadcast_to(np.eye(3), jacobian.shape)
    design = np.concatenate([jacobian, eye], axis=2).reshape(-1, 6)
    rhs = delta_force.ravel()
    if prior is not None:
        design = np.vstack([design, np.eye(3, 6) * (SIGMA_ACC / sigma)])
        rhs = np.r_[rhs, prior * (SIGMA_ACC / sigma)]
    return np.linalg.lstsq(design, rhs, rcond=None)[0]


def refine_extrinsics(t, robot, lidar_gyro, lidar_acc, jacobian, initial, prior, sigma):
    def residual(x):
        rotation = Rotation.from_rotvec(x[:3])
        times = t - x[6]
        gyro = rotation.apply(lidar_gyro(times)) + x[7:10] - robot[:, :3]
        acc = rotation.apply(lidar_acc(times)) - robot[:, 3:] - jacobian @ x[3:6] - x[10:]
        terms = [gyro.ravel() / SIGMA_GYRO, acc.ravel() / SIGMA_ACC]
        if prior is not None:
            terms.append((x[3:6] - prior) / sigma)
        return np.concatenate(terms)

    return optimize(residual, initial, 6, 1.)


def rms(errors):
    return np.sqrt(np.mean(errors**2, axis=0)).tolist()


def solve(data, cad, mode='cad_prior', cad_prior_sigma=.02):
    if mode not in MODES:
        raise ValueError(f'Unknown calibration mode: {mode}')
    if mode == 'cad_prior' and (not np.isfinite(cad_prior_sigma) or cad_prior_sigma <= 0):
        raise ValueError('cad_prior_sigma must be finite and positive')
    validate_cad(cad, data)
    rotation_only = mode == 'rotation_only'
    source_frame = str(data.get('source_frame', 'lidar_imu'))
    if source_frame not in ('lidar_imu', 'lidar_cloud'):
        raise ValueError('Invalid source_frame')
    cloud = source_frame == 'lidar_cloud'
    if cloud and not rotation_only:
        raise ValueError('Use rotation_only for --odom. Dual IMU acceleration required.')
    r_mi, p_mi = transform(cad.get('mount_to_reference_imu', IDENTITY), 'mount_to_reference_imu')
    nominal, p_ms = transform(cad.get('mount_to_lidar_imu'), 'mount_to_lidar_imu')
    streams = [read_stream(data, cad, name, rotation_only) for name in ('robot', 'lidar')]
    grid, (robot, lidar), step, stats = prepare(streams)
    use = fit_window(grid)
    t = grid[use]
    target = robot[use]
    lidar_gyro = interp1d(grid, lidar[:, :3], axis=0)
    source = data.get('timestamp_source', cad.get('timestamp_source', 'header'))
    report = dict(mode=mode, timestamp_source=str(source), estimate_time_offset=True,
                  robot=stats[0], lidar=stats[1])
    if not rotation_only:
        jacobian = lever_jacobian(robot[:, :3], step)[use]
        report.update(check_observability(jacobian, strict=mode == 'full'))

    fallback = r_mi.inv() * nominal if mode == 'cad_prior' else None
    gyro_fit, observable = solve_rotation(t, target[:, :3], lidar_gyro, step, fallback)
    rotation = Rotation.from_rotvec(gyro_fit[:3])
    dt, bg = gyro_fit[3], gyro_fit[4:]
    result = deepcopy(cad)
    pose = result['mount_to_lidar_imu']
    curves = []
    if not rotation_only:
        lidar_acc = interp1d(grid, lidar[:, 3:], axis=0)
        prior = r_mi.inv().apply(p_ms - p_mi) if mode == 'cad_prior' else None
        delta_force = rotation.apply(lidar_acc(t - dt)) - target[:, 3:]
        linear = solve_translation(jacobian, delta_force, prior, cad_prior_sigma)
        initial = np.r_[gyro_fit[:3], linear[:3], gyro_fit[3:], linear[3:]]
        fit = refine_extrinsics(t, target, lidar_gyro, lidar_acc, jacobian, initial,
                                prior, cad_prior_sigma)
        rotation = Rotation.from_rotvec(fit[:3])
        lever, dt, bg, ba = fit[3:6], fit[6], fit[7:10], fit[10:]
        corrected = rotation.apply(lidar_acc(t - dt)) - jacobian @ lever - ba
        curves = [target[:, 3:], corrected]
        position = p_mi + r_mi.apply(lever)
        pose['xyz'] = position.tolist()
        diff = (position - p_ms) * 1000
        report.update(acc_bias_m_s2=ba.tolist(), acc_rms_m_s2=rms(corrected - target[:, 3:]),
                      cad_translation_diff_mm=dict(xyz=diff.tolist(),
                                                   norm=float(np.linalg.norm(diff))))
    mount = r_mi * rotation
    if cloud:
        mount = mount * Rotation.from_euler('xyz', cad['lidar_imu_to_cloud']['rpy']).inv()
    pose['rpy'] = mount.as_euler('xyz').tolist()
    aligned = rotation.apply(lidar_gyro(t - dt)) + bg
    report.update(dt_s=float(dt), gyro_bias_rad_s=bg.tolist(), rotation_observable=observable,
                  rms_rad_s=rms(aligned - target[:, :3]),
                  cad_difference_deg=float(np.rad2deg((nominal.inv() * mount).magnitude())),
                  rpy=pose['rpy'], xyz=pose['xyz'])
    rows = np.column_stack([t, target[:, :3], aligned, *curves])
    return result, report, rows[::max(1, len(t) // 600)].tolist()


def save_yaml(path, result):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(result, sort_keys=False), encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--cad', type=Path, required=True)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--mode', choices=MODES, default='cad_prior')
    parser.add_argument('--cad-prior-sigma', type=float, default=.02, help='CAD prior sigma in m')
    args = parser.parse_args()
    with np.load(args.recording, allow_pickle=False) as data:
        result, report, _ = solve(data, yaml.safe_load(args.cad.read_text()),
                                  args.mode, args.cad_prior_sigma)
    print(json.dumps(report, indent=2, allow_nan=False))
    if args.output:
        save_yaml(args.output, result)
