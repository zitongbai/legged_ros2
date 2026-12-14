"""Dual-IMU extrinsics, legacy recordings, rigid frames and web confirmation."""

from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from recorder import arguments, Recorder  # noqa: E402
from solver import check_observability, save_yaml, solve  # noqa: E402


def synthetic():
    t = np.arange(0., 14., .005)
    r = Rotation.from_euler('xyz', [3.13, .045, -.03])
    omega = np.stack([np.sin(2*t), np.sin(3.2*t), np.cos(1.3*t + .22*t*t)], axis=1)
    delay = .037
    rng = np.random.default_rng(42)
    a = np.column_stack([t + delay + rng.normal(0., .0001, len(t)), omega + [.01, .02, -.01]])
    b = np.column_stack([t, r.inv().apply(omega)])
    data = dict(mount_frame='upper_body', robot_gyro=a, lidar_gyro=b, source_frame='lidar_imu',
                frames=['reference_imu', 'livox_frame'], timestamp_source='reception_time')
    cad = dict(mount_frame='upper_body', reference_imu_frame='reference_imu',
               timestamp_source='reception_time',
               mount_to_lidar_imu=dict(rpy=[3.14, .04, 0.], xyz=[.01, .02, .37]),
               lidar_imu_to_cloud=dict(rpy=[0., 0., 0.], xyz=[-.011, -.02329, .04412]))
    return data, cad, r, delay


def make_recorder(tmp_path, cad, *options):
    path = tmp_path / 'cad.yaml'
    path.write_text(yaml.safe_dump(cad))
    return Recorder(arguments().parse_args(['--cad', str(path), *options]))


def test_default_recording_directory(tmp_path, monkeypatch):
    import recorder

    workspace = Path(__file__).resolve().parents[5]
    assert recorder.CALIBRATION_ROOT == workspace / 'work_dirs/calibration'
    root = tmp_path / 'work_dirs/calibration'
    monkeypatch.setattr(recorder, 'CALIBRATION_ROOT', root)
    monkeypatch.chdir(tmp_path)
    description = tmp_path / 'demo_description/config/calibration'
    description.mkdir(parents=True)
    first = make_recorder(description, {'mount_frame': 'base'})
    second = make_recorder(description, {'mount_frame': 'base'})
    assert first.run_dir.parent == root / 'demo'
    assert first.run_dir != second.run_dir
    assert not root.exists()
    first.save()
    assert (first.run_dir / 'recording.npz').is_file()
    assert not second.run_dir.exists()
    assert make_recorder(tmp_path, {'mount_frame': 'base'}).run_dir.parent == root / 'cad'


def test_replay_and_rotation(tmp_path):
    data, cad, r, delay = synthetic()
    path = tmp_path / 'raw.npz'
    np.savez(path, **data)
    recorder = make_recorder(tmp_path, cad, '--input', str(path))
    recorder.open()
    result, report, _ = solve(recorder.data(), cad, 'rotation_only')
    assert abs(report['dt_s'] - delay) < .001
    error = (r.inv() * Rotation.from_euler('xyz', report['rpy'])).magnitude()
    assert np.rad2deg(error) < .2
    assert max(report['rms_rad_s']) < .01
    path = tmp_path / 'result.yaml'
    save_yaml(path, result)
    saved = yaml.safe_load(path.read_text())
    saved['mount_to_lidar_imu']['rpy'] = cad['mount_to_lidar_imu']['rpy']
    assert saved == cad


def test_bad_inputs():
    data, cad, _, _ = synthetic()
    data['frames'][0] = 'other_imu'
    with pytest.raises(ValueError, match='reference_imu_frame'):
        solve(data, cad, 'rotation_only')
    data['frames'][0] = 'reference_imu'
    data['robot_gyro'][:, 1:] = 0.
    with pytest.raises(ValueError, match='axes'):
        solve(data, cad, 'rotation_only')


def test_odom(tmp_path):
    from nav_msgs.msg import Odometry
    recorder = make_recorder(tmp_path, {'mount_frame': 'base'}, '--odom', '/Odometry')
    for i in range(3):
        msg = Odometry(child_frame_id='body')
        msg.header.stamp.sec = 1 + i
        msg.pose.pose.orientation.z = np.sin(.1 * i)
        msg.pose.pose.orientation.w = np.cos(.1 * i)
        recorder.append(1, msg)
    np.testing.assert_allclose(recorder.data()['lidar_gyro'],
                               [[1.5, 0., 0., .2], [2.5, 0., 0., .2]])


def test_go2_reference_imu():
    from sensor_msgs.msg import Imu

    description = Path(__file__).resolve().parents[3] / 'robots/go2_description'
    cad = description / 'config/calibration/lidar_extrinsics.yaml'
    recorder = Recorder(arguments().parse_args([
        '--cad', str(cad), '--robot-imu', '/imu_state_broadcaster/imu']))
    assert recorder.reference == 'imu_link'
    for mode in ('broadcasters_only', 'static', 'rl'):
        config = description / 'config/ros2_control' / f'{mode}.yaml'
        broadcaster = yaml.safe_load(config.read_text())['imu_state_broadcaster']
        assert broadcaster['ros__parameters']['frame_id'] == recorder.reference

    msg = Imu()
    msg.header.stamp.sec = 1
    msg.header.frame_id = 'imu'
    with pytest.raises(ValueError, match='reference_imu_frame'):
        recorder.append(0, msg)
    msg.header.frame_id = 'imu_link'
    recorder.append(0, msg)
    assert recorder.data()['frames'][0] == 'imu_link'


def test_custom_mount(tmp_path):
    from sensor_msgs.msg import Imu

    data, cad, expected, _ = synthetic()
    cad.update(mount_frame='k1_chest', reference_imu_frame='k1_imu', timestamp_source='header')
    recorder = make_recorder(tmp_path, cad, '--robot-imu', '/sensors/reference')
    assert recorder.topics[0] == '/sensors/reference'
    msg = Imu()
    msg.header.frame_id = 'other_imu'
    msg.header.stamp.sec = 1
    with pytest.raises(ValueError, match='reference_imu_frame'):
        recorder.append(0, msg)
    msg.header.frame_id = 'k1_imu'
    recorder.append(0, msg)
    assert recorder.data()['timestamp_source'] == 'header'
    data.update(mount_frame='k1_chest', timestamp_source='header')
    data['frames'][0] = 'k1_imu'
    result, report, _ = solve(data, cad, 'rotation_only')
    assert result['mount_frame'] == 'k1_chest'
    assert result['reference_imu_frame'] == 'k1_imu'
    assert report['timestamp_source'] == 'header'
    assert (expected.inv() * Rotation.from_euler('xyz', report['rpy'])).magnitude() < .001


def test_mismatched_recording(tmp_path):
    data, cad, _, _ = synthetic()
    path = tmp_path / 'raw.npz'
    np.savez(path, **data)
    for key, value in [('mount_frame', 'other'), ('reference_imu_frame', 'other'),
                       ('timestamp_source', 'header')]:
        with pytest.raises(ValueError, match=key):
            make_recorder(tmp_path, {**cad, key: value}, '--input', str(path)).open()
    with pytest.raises(ValueError, match='mount_frame'):
        solve(data, {**cad, 'mount_frame': ' '})


def dual_imu(motion='multi'):
    """Independent analytic derivatives, unequal sample rates and unlike sensor units."""
    delay = .0373
    r_is = Rotation.from_euler('xyz', [2.98, -.17, .13])
    lever = np.array([.053, -.026, .228])
    bg, ba = np.array([.01, -.02, .013]), np.array([.13, -.07, .08])
    reference = dict(xyz=[-.039, .012, .147], rpy=[.17, -.21, .08])
    r_mi = Rotation.from_euler('xyz', reference['rpy'])
    r_ms = r_mi * r_is
    xyz = r_mi.apply(lever) + reference['xyz']
    nominal = dict(xyz=(xyz + [.012, -.017, .023]).tolist(), rpy=[3., -.2, .18])
    cad = dict(mount_frame='mount', reference_imu_frame='reference',
               mount_to_reference_imu=reference, mount_to_lidar_imu=nominal,
               robot_acc_unit='m_s2', lidar_acc_unit='g',
               lidar_imu_to_cloud=dict(xyz=[.01, 0., 0.], rpy=[.03, .2, .4]))

    def stream(t, robot):
        rates = np.array([2.1, 3.2, 4.3])
        phase = t[:, None] * rates + [.4, -.1, .27]
        omega = np.sin(phase)
        alpha = rates * np.cos(phase)
        if motion == 'single':
            omega[:, :2] = alpha[:, :2] = 0.
        if motion == 'constant':
            omega[:] = [.1, .2, 1.]
            alpha[:] = 0.
        force = np.column_stack([np.sin(t), 1.2*np.cos(2*t), 9.8 + .35*np.sin(3*t)])
        if robot:
            return np.column_stack([t + delay, omega, force])
        diff = np.cross(alpha, lever) + np.cross(omega, np.cross(omega, lever))
        return np.column_stack([t, r_is.inv().apply(omega - bg),
                                r_is.inv().apply(force + diff + ba) / 9.80665])

    data = dict(robot_imu=stream(np.arange(0., 12., .002), True),
                lidar_imu=stream(np.arange(0., 12., .005), False),
                frames=['reference', 'lidar'], source_frame='lidar_imu')
    return data, cad, xyz, r_ms, delay, bg, ba


def test_full_accuracy():
    data, cad, xyz, rotation, delay, bg, ba = dual_imu()
    result, report, curves = solve(data, cad, 'full')
    pose = result['mount_to_lidar_imu']
    assert np.linalg.norm(pose['xyz'] - xyz) < .001
    assert np.rad2deg((rotation.inv() * Rotation.from_euler('xyz', pose['rpy'])).magnitude()) < .05
    assert abs(report['dt_s'] - delay) < .0005
    np.testing.assert_allclose(report['gyro_bias_rad_s'], bg, atol=.0005)
    np.testing.assert_allclose(report['acc_bias_m_s2'], ba, atol=.002)
    assert max(report['acc_rms_m_s2']) < .005
    assert report['translation_observable']
    assert max(report['translation_std_mm']) < 25.
    assert len(curves[0]) == 13
    np.testing.assert_allclose(report['cad_translation_diff_mm']['xyz'], [-12, 17, -23], atol=1.)
    assert {**result, 'mount_to_lidar_imu': cad['mount_to_lidar_imu']} == cad


@pytest.mark.parametrize('motion', ['constant', 'single'])
def test_weak_excitation(motion):
    data, cad, *_ = dual_imu(motion)
    with pytest.raises(ValueError, match='平移激励不足'):
        solve(data, cad, 'full')
    _, report, _ = solve(data, cad)
    assert report['mode'] == 'cad_prior'
    assert not report['translation_observable']
    assert not report['rotation_observable']
    assert report['translation_std_mm'][2] is None
    diff = np.array(report['xyz']) - cad['mount_to_lidar_imu']['xyz']
    r_mi = Rotation.from_euler('xyz', cad['mount_to_reference_imu']['rpy'])
    assert abs(r_mi.inv().apply(diff)[2]) < 1e-6
    if motion == 'constant':
        assert np.linalg.norm(diff) < 1e-6


def test_units_and_config():
    data, cad, *_ = dual_imu()
    for unit in ['m_s2', 'gal']:
        with pytest.raises(ValueError, match='lidar_acc_unit'):
            solve(data, {**cad, 'lidar_acc_unit': unit})
    for bad in [None, {}, dict(xyz=[0, 0], rpy=[0]*3), dict(xyz=[0]*3, rpy=[np.nan]*3)]:
        with pytest.raises(ValueError, match='mount_to_reference_imu'):
            solve(data, {**cad, 'mount_to_reference_imu': bad})
    with pytest.raises(ValueError, match='sigma'):
        solve(data, cad, cad_prior_sigma=0.)


def test_capture_and_unit_override(tmp_path):
    from sensor_msgs.msg import Imu
    cad = dict(mount_frame='mount', robot_acc_unit='g', lidar_acc_unit='m_s2')
    path = tmp_path / 'data.npz'
    recorder = make_recorder(tmp_path, cad, '--robot-acc-unit', 'm_s2', '--lidar-acc-unit',
                             'g', '--record', str(path))
    for index, force in enumerate((9.8, 1.)):
        msg = Imu()
        msg.header.stamp.sec = 2
        msg.header.frame_id = 'imu'
        msg.angular_velocity.x = .7
        msg.linear_acceleration.z = force
        recorder.append(index, msg)
    recorder.save()
    replay = make_recorder(tmp_path, cad, '--input', str(path))
    replay.open()
    data = replay.data()
    assert data['robot_acc_unit'] == 'm_s2' and data['lidar_acc_unit'] == 'g'
    for name, force in [('robot', 9.8), ('lidar', 1.)]:
        np.testing.assert_allclose(data[name + '_imu'], [[2., .7, 0., 0., 0., 0., force]])
        np.testing.assert_allclose(data[name + '_gyro'], [[2., .7, 0., 0.]])


def test_legacy_and_odometry_modes(tmp_path):
    from nav_msgs.msg import Odometry

    data, cad, rotation, _ = synthetic()
    path = tmp_path / 'legacy.npz'
    np.savez(path, **data)
    legacy = make_recorder(tmp_path, cad, '--input', str(path))
    legacy.open()
    assert legacy.data()['robot_imu'].shape == (0, 7)
    cad['mount_to_reference_imu'] = dict(xyz=[.1, .2, .3], rpy=[.3, -.1, .05])
    cad['lidar_imu_to_cloud']['rpy'] = [.03, .12, .04]
    r_mi = Rotation.from_euler('xyz', cad['mount_to_reference_imu']['rpy'])
    r_sl = Rotation.from_euler('xyz', cad['lidar_imu_to_cloud']['rpy'])
    odom = make_recorder(tmp_path, cad, '--odom', '/odom', '--odom-child', 'lidar_cloud')
    odom.frames[0] = data['frames'][0]
    odom.rows[0] = data['robot_gyro'].tolist()
    pose = Rotation.identity()
    for i in range(len(data['lidar_gyro']) + 1):
        msg = Odometry(child_frame_id='cloud')
        ns = i * 5000000 + 1000000000 - 2500000
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 1000000000)
        q = msg.pose.pose.orientation
        q.x, q.y, q.z, q.w = pose.as_quat()
        odom.append(1, msg)
        if i < len(data['lidar_gyro']):
            omega = r_sl.inv().apply(data['lidar_gyro'][i, 1:])
            pose = pose * Rotation.from_rotvec(omega * .005)
    for row in odom.rows[0]:
        row[0] += 1.
    for recording in (odom.data(), legacy.data()):
        result, report, _ = solve(recording, cad, 'rotation_only')
        assert result['mount_to_lidar_imu']['xyz'] == cad['mount_to_lidar_imu']['xyz']
        actual = Rotation.from_euler('xyz', report['rpy'])
        assert ((r_mi * rotation).inv() * actual).magnitude() < .001
        for mode in ('full', 'cad_prior'):
            with pytest.raises(ValueError, match='acceleration'):
                solve(recording, cad, mode)


def test_web_modes_and_confirmation(tmp_path):
    from http.server import HTTPServer
    import json
    from threading import Thread
    from urllib.error import HTTPError
    from urllib.request import Request, urlopen

    import web_tool

    data, cad, xyz, rotation, *_ = dual_imu()
    path = tmp_path / 'replay.npz'
    output = tmp_path / 'custom' / 'extrinsics.yaml'
    np.savez(path, **data)
    recorder = make_recorder(tmp_path, cad, '--input', str(path))
    recorder.open()
    with HTTPServer(('127.0.0.1', 0), web_tool.Handler) as server:
        server.session = web_tool.Session(recorder, output)
        thread = Thread(target=server.serve_forever, args=(.01,))
        thread.start()

        def request(endpoint, body=None):
            url = f'http://127.0.0.1:{server.server_port}/{endpoint}'
            payload = None if body is None else json.dumps(body).encode()
            req = Request(url, data=payload, headers={'X-Calibration': '1'})
            with urlopen(req, timeout=10) as response:
                return json.load(response)

        try:
            status = request('status')
            assert status['observability']['translation_observable']
            assert status['replay'] and status['record'] == str(path)
            assert status['path'] == str(output)
            for action in ('start', 'stop'):
                with pytest.raises(HTTPError):
                    request(action, {})
            tokens = []
            for mode in ('rotation_only', 'cad_prior', 'full'):
                response = request('solve', dict(mode=mode))
                tokens.append(response['token'])
                assert response['report']['mode'] == mode
                assert len(response['curves'][0]) == (7 if mode == 'rotation_only' else 13)
                assert not output.exists()
            with pytest.raises(HTTPError):
                request('save', {'token': tokens[0]})
            assert request('save', {'token': tokens[-1]})['saved']
            assert request('status')['saved']
            assert request('result')['report']['mode'] == 'full'
            assert request('save', {'token': tokens[-1]})['overwrite']
            saved = yaml.safe_load(output.read_text())
            pose = saved['mount_to_lidar_imu']
            assert np.linalg.norm(pose['xyz'] - xyz) < .001
            assert (rotation.inv() * Rotation.from_euler('xyz', pose['rpy'])).magnitude() < .001
            with pytest.raises(HTTPError):
                request('solve', dict(mode='bogus'))
            with pytest.raises(HTTPError):
                request('save', {})
        finally:
            server.shutdown()
            thread.join()


def test_manual_recording_boundaries(tmp_path, monkeypatch):
    import recorder
    from sensor_msgs.msg import Imu
    from web_tool import Session

    monkeypatch.setattr(recorder, 'CALIBRATION_ROOT', tmp_path)
    _, cad, *_ = dual_imu()
    rec = make_recorder(tmp_path, cad)
    session = Session(rec)

    def send(i):
        for index, name in enumerate(['reference', 'lidar']):
            msg = Imu()
            msg.header.frame_id = name
            msg.header.stamp.sec = 1
            msg.header.stamp.nanosec = 5000000 * i
            msg.linear_acceleration.z = 1. if index else 9.80665
            session.receive(index, msg)

    with pytest.raises(ValueError):
        session.start()
    send(0)
    assert session.status()['online'] == [True, True]
    assert session.status()['count'] == [0, 0]
    assert session.status()['record'] is None
    session.start()
    with pytest.raises(ValueError):
        session.start()
    for i in range(1, 41):
        send(i)
    with monkeypatch.context() as patch:
        patch.setattr(rec, 'data', lambda: pytest.fail('status must not rebuild IMU arrays'))
        assert session.status()['count'] == [40, 40]
        assert [len(x) for x in session.streams] == [40, 40]
    with pytest.raises(ValueError):
        session.fit('full')
    session.stop()
    send(41)
    status = session.status()
    assert status['phase'] == 'finished' and status['started'] and status['ended']
    assert status['count'] == [40, 40]
    with pytest.raises(ValueError):
        session.fit('full')
    with np.load(status['record']) as raw:
        for key in ('robot_imu', 'lidar_imu'):
            np.testing.assert_allclose(raw[key][:, 0], 1 + .005 * np.arange(1, 41))
    assert not Path(status['path']).exists()
    session.start()
    assert session.status()['count'] == [0, 0]
    assert session.status()['energy'] == [0., 0., 0.]
    assert rec.record_path != Path(status['record'])
    assert Path(status['record']).exists()


def test_preview_distinguishes_single_axis_and_independent_rotations():
    from recorder import motion_preview
    from web_tool import ENERGY_GUIDE

    t = np.arange(0., 12., .005)
    w = np.sin(3*t)
    one = np.column_stack([t, w, w, w])
    two = np.column_stack([t, w, np.cos(5*t), np.zeros(len(t))])
    tilted = motion_preview([one, one], {}, False)
    assert min(tilted['energy']) > ENERGY_GUIDE > tilted['second_energy']
    assert motion_preview([two, one], {}, False)['second_energy'] < ENERGY_GUIDE
    info = motion_preview([two, two], {}, False)
    assert info['second_energy'] > ENERGY_GUIDE and info['energy'][2] == 0


def test_preview_matches_full_fit_and_rejects_disjoint_clocks():
    from recorder import motion_preview

    data, cad, *_ = dual_imu()
    streams = [data['robot_imu'], data['lidar_imu']]
    preview = motion_preview(streams, cad, True)
    _, report, _ = solve(data, cad, 'full')
    np.testing.assert_allclose(preview['observability']['translation_std_mm'],
                               report['translation_std_mm'])
    streams[1][:, 0] += 20
    with pytest.raises(ValueError, match='overlapping'):
        motion_preview(streams, cad, True)


def test_gyro_only_archive_without_metadata(tmp_path):
    data, cad, _, delay = synthetic()
    path = tmp_path / 'gyro_only.npz'
    np.savez(path, robot_gyro=data['robot_gyro'], lidar_gyro=data['lidar_gyro'])
    recorder = make_recorder(tmp_path, cad, '--input', str(path))
    recorder.open()
    _, report, _ = solve(recorder.data(), cad, 'rotation_only')
    assert abs(report['dt_s'] - delay) < .001
    with pytest.raises(ValueError, match='acceleration'):
        solve(recorder.data(), cad)


def test_std_gate_after_bias_elimination():
    # A constant, large Jacobian must not mask weak excitation after centering.
    jacobian = np.array([95. * np.eye(3), 105. * np.eye(3)])
    stats = check_observability(jacobian)
    assert stats['translation_min_eig'] == pytest.approx(50.)
    assert stats['translation_cond'] == pytest.approx(1.)
    np.testing.assert_allclose(stats['translation_std_mm'], [300 / np.sqrt(50)] * 3)
    with pytest.raises(ValueError, match='平移激励不足'):
        check_observability(jacobian, strict=True)


def test_go2_reference_mount_matches_xacro():
    description = Path(__file__).resolve().parents[3] / 'robots/go2_description'
    cad = yaml.safe_load((description / 'config/calibration/lidar_extrinsics.yaml').read_text())
    urdf = ET.fromstring(subprocess.check_output(
        ['xacro', description / 'urdf/robot.xacro', 'enable_lowlevel_write:=false']))
    base = urdf.find("joint[@name='floating_base']")
    imu = urdf.find("joint[@name='imu_joint']")
    assert base.get('type') == imu.get('type') == 'fixed'
    assert base.find('parent').get('link') == cad['mount_frame']
    assert base.find('child').get('link') == imu.find('parent').get('link')
    assert imu.find('child').get('link') == cad['reference_imu_frame']
    for key, expected in [('xyz', [-.02557, 0., .04232]), ('rpy', [0., 0., 0.])]:
        np.testing.assert_allclose(np.fromstring(base.find('origin').get(key), sep=' '), np.zeros(3))
        np.testing.assert_allclose(np.fromstring(imu.find('origin').get(key), sep=' '), expected)
        np.testing.assert_allclose(cad['mount_to_reference_imu'][key], expected)
    assert cad['robot_acc_unit'] == 'm_s2'
    assert cad['lidar_acc_unit'] == 'g'


def test_g1_reference_mount_matches_xacro():
    description = Path(__file__).resolve().parents[3] / 'robots/g1_description'
    cad = yaml.safe_load((description / 'config/calibration/lidar_extrinsics.yaml').read_text())
    root = ET.parse(description / 'urdf/g1_29dof_rev_1_0_macro.urdf.xacro')
    origin = root.find(".//joint[@name='imu_in_torso_joint']/origin")
    for key in ('xyz', 'rpy'):
        np.testing.assert_allclose(cad['mount_to_reference_imu'][key],
                                   np.fromstring(origin.get(key), sep=' '))
    assert cad['robot_acc_unit'] == 'm_s2'
    assert cad['lidar_acc_unit'] == 'g'


@pytest.mark.parametrize('robot, profile, reference, lidar', [
    ('g1', 'unitree', '/imu_in_torso/data', '/utlidar/imu_livox_mid360'),
    ('g1', 'livox', '/imu_in_torso/data', '/livox/imu'),
    ('go2', 'livox', '/imu_state_broadcaster/imu', '/livox/imu'),
])
def test_sensor_profiles(robot, profile, reference, lidar):
    config = Path(__file__).resolve().parents[3] / 'robots' / f'{robot}_description' / 'config'
    opts = ['--cad', str(config / 'calibration/lidar_extrinsics.yaml'),
            '--sensors', str(config / 'sensors' / f'{profile}.yaml')]
    assert Recorder(arguments().parse_args(opts)).topics == [reference, lidar]
    overrides = ['--robot-imu', '/custom', '--lidar-imu', '/second']
    assert Recorder(arguments().parse_args(opts + overrides)).topics == ['/custom', '/second']
    odom = Recorder(arguments().parse_args(opts + ['--odom', '/Odometry']))
    assert odom.topics == [reference, '/Odometry']
    assert odom.types[1] == 'nav_msgs/msg/Odometry'


def test_sensor_profile_validation(tmp_path):
    path = tmp_path / 'sensors.yaml'
    cad = dict(mount_frame='base', reference_imu_frame='reference')
    imu = dict(topic='/body', frame_id='reference')
    opts = ['--sensors', str(path)]
    for bad in [{}, {'robot_imu': imu}, {'robot_imu': imu, 'lidar': {'imu_topic': '/body'}},
                {'robot_imu': dict(imu, frame_id='other'), 'lidar': {'imu_topic': '/sensor'}}]:
        path.write_text(yaml.safe_dump(bad))
        with pytest.raises(ValueError):
            make_recorder(tmp_path, cad, *opts)
    assert make_recorder(tmp_path, cad).topics == ['/reference/data', '/livox/imu']
