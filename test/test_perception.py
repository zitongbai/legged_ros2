"""Validate sensor profiles, perception launch, recording and optional SDK integration."""

from ipaddress import IPv4Address
import json
from pathlib import Path
import subprocess

from legged_description.bringup import share
import pytest
import yaml


ADAPTER = 'g1_secondary_imu_node'
DRIVER = 'livox_ros_driver2_node'


@pytest.mark.parametrize('package, entry, args, expected', [
    ('g1_description', 'sensors', {}, [ADAPTER, DRIVER]),
    ('g1_description', 'sensors', {'sensors': 'unitree'}, [ADAPTER]),
    ('g1_description', 'sensors', {'sensors': 'livox'}, [ADAPTER, DRIVER]),
    ('go2_description', 'sensors', {}, [DRIVER]),
    ('g1_description', 'lidar', {}, [DRIVER]),
    ('go2_description', 'lidar', {}, [DRIVER]),
])
def test_launch_plan(plan, package, entry, args, expected):
    nodes = plan(package, entry, **args)
    assert [name for name, _ in nodes] == expected
    if DRIVER in expected:
        params, = dict(nodes)[DRIVER]
        path = Path(params['user_config_path'])
        assert path == share(package) / 'config/sensors/MID360_config.json'
        device, = json.loads(path.read_text())['lidar_configs']
        assert IPv4Address(device['ip']).is_private
        assert not any(device['extrinsic_parameter'].values())
        assert params['frame_id'] == 'lidar_cloud'


def test_driver_uses_calibrated_cloud_frame(plan, tmp_path):
    override = tmp_path / 'calibration.yaml'
    override.write_text('lidar_cloud_frame: custom_cloud')
    driver, = dict(plan('g1_description', 'lidar', lidar_extrinsics_file=str(override)))[DRIVER]
    assert driver['frame_id'] == 'custom_cloud'


def test_frame_contract(package):
    config = share(package) / 'config'
    loc = yaml.safe_load((config / 'perception/localization.yaml').read_text())
    elev = yaml.safe_load((config / 'perception/elevation.yaml').read_text())
    elev = elev['legged_elevation']['ros__parameters']
    calibration = yaml.safe_load((config / 'calibration/lidar_extrinsics.yaml').read_text())
    assert 'sensors' not in loc
    assert loc['anchor_frame'] == elev['frame_id'] == elev['body_frame']
    assert loc.get('odom_frame', 'odom') == elev.get('odom_frame', 'odom')
    assert loc.get('sensor_frame', 'lidar_imu') == elev.get('sensor_frame', 'lidar_imu')
    assert calibration['lidar_imu_frame'] == loc.get('sensor_frame', 'lidar_imu')
    assert loc.get('lidar_body_frame', 'body') in elev.get('accepted_cloud_frames', ['body'])


def test_perception(plan, package, tmp_path):
    root = share(package)
    backend = tmp_path / 'backend.yaml'
    backend.write_text('{}')
    (tmp_path / 'lib/python3.10/site-packages/elevation_mapping_cupy').mkdir(parents=True)
    loc = dict(plan(package, 'localization', fast_lio_config=str(backend), use_rviz='true'))
    extra = ['imu_propagator_node'] if package == 'g1_description' else []
    assert set(loc) == {'fastlio_mapping', 'robot_odom_bridge_node', *extra, 'rviz2'}
    if extra:
        enabled = dict(plan(package, 'localization'))
        assert enabled['imu_propagator_node'][0] == root / 'config/perception/fast_lio.yaml'
        off = dict(plan(package, 'localization', enable_imu_propagation='false'))
        assert 'imu_propagator_node' not in off
        assert not off['robot_odom_bridge_node'][0]['enable_imu_propagation']
    bridge, = loc['robot_odom_bridge_node']
    assert Path(bridge['config_file']) == root / 'config/perception/localization.yaml'
    if package == 'g1_description':
        cfg = yaml.safe_load(Path(bridge['config_file']).read_text())
        assert bridge.get('auto_init_on_startup', cfg['auto_init_on_startup']) is True
        manual = dict(plan(package, 'localization', fast_lio_config=str(backend),
                           auto_init_on_startup='false'))
        assert manual['robot_odom_bridge_node'][0]['auto_init_on_startup'] is False
    assert loc['fastlio_mapping'][1]['common.lid_topic'] == '/livox/lidar'
    assert loc['fastlio_mapping'][1]['common.imu_topic'] == bridge['imu_topic'] == '/livox/imu'
    elev = dict(plan(package, 'elevation', venv_path=str(tmp_path), use_rviz='true'))
    assert set(elev) == {'elevation_height_scan_node', 'rviz2'}
    config, debug = elev['elevation_height_scan_node']
    assert config == root / 'config/perception/elevation.yaml'
    assert debug['publish_debug_cloud'] is True
    elev_no_debug = dict(plan(package, 'elevation', venv_path=str(tmp_path), use_rviz='true',
                              publish_debug_cloud='false'))
    assert elev_no_debug['elevation_height_scan_node'][1]['publish_debug_cloud'] is False
    loc_frame = 'odom' if package == 'g1_description' else 'camera_init'
    for nodes, name, frame, topic in [(loc, 'localization', loc_frame, '/Odometry'),
                                      (elev, 'elevation', 'odom', '/legged_elevation/debug_cloud')]:
        path, = nodes['rviz2']
        assert path == root / 'rviz2' / f'{name}.rviz'
        view = yaml.safe_load(path.read_text())['Visualization Manager']
        assert view['Global Options']['Fixed Frame'] == frame
        assert topic in [d.get('Topic', {}).get('Value') for d in view['Displays']]
        if package == 'g1_description' and name == 'localization':
            robot, = [d for d in view['Displays'] if d['Class'] == 'rviz_default_plugins/RobotModel']
            assert robot['Enabled'] and robot['Visual Enabled']
            assert robot['Description Topic']['Value'] == '/robot_description'
            assert robot['Description Topic']['Durability Policy'] == 'Transient Local'


def test_onboard_and_replay(plan, tmp_path):
    backend = tmp_path / 'backend.yaml'
    backend.write_text('{}')
    profile = share('g1_description') / 'config/sensors/unitree.yaml'
    for selection in ('unitree', str(profile)):
        nodes = dict(plan('g1_description', 'localization', sensors=selection,
                          fast_lio_config=str(backend), auto_init_on_startup='true'))
        assert set(nodes) == {'fastlio_mapping', 'robot_odom_bridge_node', 'imu_propagator_node'}
        assert nodes['imu_propagator_node'][1]['common.imu_topic'] == '/utlidar/imu_livox_mid360'
        assert nodes['fastlio_mapping'][1]['preprocess.lidar_type'] == 2
        bridge, = nodes['robot_odom_bridge_node']
        assert bridge['imu_topic'] == '/utlidar/imu_livox_mid360'
        assert bridge['auto_init_on_startup'] is True


def test_open_loop_recording_topics():
    script = Path(__file__).resolve().parents[1] / 'scripts/real/record_open_loop.sh'
    topics = subprocess.check_output(
        ['bash', script, '--topics'], text=True).split()
    assert len(set(topics)) == len(topics)
    assert {'/fast_lio/state', '/livox/imu', '/livox/lidar', '/anchor_pose_propagated',
            '/height_scan', '/tf_static', '/robot_description'} <= set(topics)


def test_livox_sdk_keeps_bundled_logger_private():
    workspace = Path(__file__).resolve().parents[3]
    library = workspace / 'install/livox_sdk/lib/liblivox_lidar_sdk_shared.so'
    if not library.exists():
        pytest.skip('Optional Livox SDK has not been built')
    exports = subprocess.check_output(['nm', '-D', '--defined-only', str(library)], text=True)
    symbols = {line.split()[-1] for line in exports.splitlines()}
    assert {'LivoxLidarSdkInit', 'LivoxLidarSdkUninit'} <= symbols
    assert not any('spdlog' in name or '3fmt' in name for name in symbols)
