"""Exercise installed launch files and Xacro without starting any ROS processes."""

import json
from pathlib import Path
import runpy
from unittest.mock import patch
from xml.etree import ElementTree

from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
from legged_description.launch import include, share
import pytest
import yaml


ADAPTER = 'g1_secondary_imu_node'
DRIVER = 'livox_ros_driver2_node'
ROBOTS = ['g1_description', 'go2_description']


def plan(package, entry, *, reject=False, **args):
    nodes = []

    def inspect(node, context):
        executable = node.node_executable
        if not isinstance(executable, str):
            executable = executable.perform(context)
        params = evaluate_parameters(context, node._Node__parameters)
        if executable == 'spawner':
            params = [context.perform_substitution(arg[0]) for arg in node.cmd[1:]]
        if executable == 'rviz2':
            params = [Path(context.perform_substitution(node.cmd[2][0]))]
        nodes.append((executable, params))

    service = LaunchService()
    service.include_launch_description(LaunchDescription([include(package, entry, **args)]))
    with patch.object(Node, 'execute', inspect), \
            patch.object(ExecuteProcess, 'execute', side_effect=AssertionError):
        status = service.run()
    if reject:
        assert status != 0 and not nodes
    else:
        assert status == 0
    return nodes


@pytest.mark.parametrize('package, entry, args, expected', [
    ('g1_description', 'sensors', {}, [ADAPTER, DRIVER]),
    ('g1_description', 'sensors', {'sensors': 'unitree'}, [ADAPTER]),
    ('g1_description', 'sensors', {'sensors': 'livox'}, [ADAPTER, DRIVER]),
    ('go2_description', 'sensors', {}, [DRIVER]),
    ('g1_description', 'lidar', {}, [DRIVER]),
    ('go2_description', 'lidar', {}, [DRIVER]),
])
def test_launch_plan(package, entry, args, expected):
    nodes = plan(package, entry, **args)
    assert [name for name, _ in nodes] == expected
    if DRIVER in expected:
        params, = dict(nodes)[DRIVER]
        path = Path(params['user_config_path'])
        assert path == share(package) / 'config/sensors/MID360_config.json'
        device, = json.loads(path.read_text())['lidar_configs']
        assert device['ip'] == {'g1_description': '192.168.123.120',
                                'go2_description': '192.168.123.20'}[package]
        assert not any(device['extrinsic_parameter'].values())
        assert params['frame_id'] == 'lidar_cloud'


def test_driver_uses_calibrated_cloud_frame(tmp_path):
    override = tmp_path / 'calibration.yaml'
    override.write_text('lidar_cloud_frame: custom_cloud')
    driver, = dict(plan('g1_description', 'lidar', lidar_extrinsics_file=str(override)))[DRIVER]
    assert driver['frame_id'] == 'custom_cloud'


@pytest.mark.parametrize('package', ROBOTS)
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


@pytest.mark.parametrize('package', ROBOTS)
def test_perception(package, tmp_path):
    root = share(package)
    backend = tmp_path / 'backend.yaml'
    backend.write_text('{}')
    (tmp_path / 'lib/python3.10/site-packages/elevation_mapping_cupy').mkdir(parents=True)
    loc = dict(plan(package, 'localization', fast_lio_config=str(backend), use_rviz='true'))
    assert list(loc) == ['fastlio_mapping', 'robot_odom_bridge_node', 'rviz2']
    bridge, = loc['robot_odom_bridge_node']
    assert Path(bridge['config_file']) == root / 'config/perception/localization.yaml'
    assert loc['fastlio_mapping'][1]['common.lid_topic'] == '/livox/lidar'
    assert loc['fastlio_mapping'][1]['common.imu_topic'] == bridge['imu_topic'] == '/livox/imu'
    elev = dict(plan(package, 'elevation', venv_path=str(tmp_path), use_rviz='true'))
    assert list(elev) == ['elevation_height_scan_node', 'rviz2']
    config, debug = elev['elevation_height_scan_node']
    assert config == root / 'config/perception/elevation.yaml'
    assert debug['publish_debug_cloud'] is True
    elev_no_debug = dict(plan(package, 'elevation', venv_path=str(tmp_path), use_rviz='true',
                              publish_debug_cloud='false'))
    assert elev_no_debug['elevation_height_scan_node'][1]['publish_debug_cloud'] is False
    for nodes, name, frame, topic in [(loc, 'localization', 'camera_init', '/Odometry'),
                                      (elev, 'elevation', 'odom', '/legged_elevation/debug_cloud')]:
        path, = nodes['rviz2']
        assert path == root / 'rviz2' / f'{name}.rviz'
        view = yaml.safe_load(path.read_text())['Visualization Manager']
        assert view['Global Options']['Fixed Frame'] == frame
        assert topic in [d.get('Topic', {}).get('Value') for d in view['Displays']]


def test_onboard_and_replay(tmp_path):
    backend = tmp_path / 'backend.yaml'
    backend.write_text('{}')
    profile = share('g1_description') / 'config/sensors/unitree.yaml'
    for selection in ('unitree', str(profile)):
        nodes = dict(plan('g1_description', 'localization', sensors=selection,
                          fast_lio_config=str(backend), auto_init_on_startup='true'))
        assert list(nodes) == ['fastlio_mapping', 'robot_odom_bridge_node']
        assert nodes['fastlio_mapping'][1]['preprocess.lidar_type'] == 2
        bridge, = nodes['robot_odom_bridge_node']
        assert bridge['imu_topic'] == '/utlidar/imu_livox_mid360'
        assert bridge['auto_init_on_startup'] is True


@pytest.mark.parametrize('package', ROBOTS)
def test_read_only_broadcasters(package):
    entry = 'bringup_broadcasters'
    nodes = plan(package, entry)
    assert [name for name, _ in nodes] == [
        'ros2_control_node', 'robot_state_publisher', 'spawner', 'spawner']
    model, config = nodes[0][1]
    assert config == share(package) / 'config/ros2_control/broadcasters.yaml'
    xml = ElementTree.fromstring(model['robot_description'])
    assert xml.find(".//param[@name='enable_lowlevel_write']").text.lower() == 'false'
    # Passing mode='rl' must stay pinned to broadcasters and never bypass read-only rejection.
    forced = plan(package, entry, mode='rl')
    assert forced[0][1][1] == share(package) / 'config/ros2_control/broadcasters.yaml'
    plan(package, entry, reject=True, enable_lowlevel_write='true', mode='rl')


@pytest.mark.parametrize('package', ROBOTS)
@pytest.mark.parametrize('entry', ['bringup_static', 'bringup_rl'])
def test_motion_entry_opt_in(package, entry):
    for args, expected in [({}, 'false'), ({'enable_lowlevel_write': 'true'}, 'true')]:
        nodes = dict(plan(package, entry, **args))
        assert package.removesuffix('_description') + '_joy_bridge_node' in nodes
        model, *_ = nodes['ros2_control_node']
        xml = ElementTree.fromstring(model['robot_description'])
        assert xml.find(".//param[@name='enable_lowlevel_write']").text.lower() == expected


@pytest.mark.parametrize('package', ROBOTS)
@pytest.mark.parametrize('mode', ['broadcasters', 'static', 'rl'])
def test_controller_layers(package, mode):
    nodes = plan(package, 'bringup_' + mode)
    directory = share(package) / 'config/ros2_control'
    layers = ['broadcasters']
    motion = {}
    if mode != 'broadcasters':
        layers.append('static')
        motion['stand_static_controller'] = 1
        if package == 'go2_description':
            motion['sit_static_controller'] = 2
    if mode == 'rl':
        layers.append('rl')
        motion['rl_controller'] = 3
    configs = dict(nodes)['ros2_control_node'][1:]
    assert list(configs) == [directory / f'{layer}.yaml' for layer in layers]
    spawners = [(args[0], '--inactive' in args) for name, args in nodes if name == 'spawner']
    assert spawners == [('joint_state_broadcaster', False), ('imu_state_broadcaster', False),
                        *((name, True) for name in motion)]
    if motion:
        teleop, = dict(nodes)['legged_teleop_node']
        bindings = {k.removeprefix('controller_bindings.'): v for k, v in teleop.items()
                    if k.startswith('controller_bindings.')}
        assert bindings == {**motion, 'off': 9}


def test_reject_duplicate_controller():
    launch = share('legged_unitree_hardware') / 'launch/bringup.launch.py'
    names = runpy.run_path(str(launch))['controller_names']
    config = share('g1_description') / 'config/ros2_control/static.yaml'
    with pytest.raises(ValueError, match='Duplicate controller stand_static_controller'):
        names([config, config])


@pytest.mark.parametrize('package', ROBOTS)
def test_view_robot(package):
    nodes = plan(package, 'view_robot', gui='false')
    assert [name for name, _ in nodes] == ['robot_state_publisher']
    assert ElementTree.fromstring(nodes[0][1][0]['robot_description']).tag == 'robot'
