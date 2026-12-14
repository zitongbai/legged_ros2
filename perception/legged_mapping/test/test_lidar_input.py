"""Check the localization launch plan without starting a driver or ROS nodes."""

from pathlib import Path
import runpy
from unittest.mock import patch

from launch import LaunchContext
from legged_mapping.lidar_input import fast_lio_inputs, sensor_path
import pytest
import yaml


INPUT = {
    'cloud_topic': '/cloud', 'imu_topic': '/imu', 'cloud_format': 'pointcloud2_xyzir_time',
    'point_time_unit': 'ns', 'scan_lines': 4, 'scan_rate': 10,
}


@pytest.mark.parametrize('fmt, expected', [('pointcloud2_xyzir_time', 2), ('livox_custom', 1)])
def test_launch_inputs(tmp_path, fmt, expected):
    config = tmp_path / 'perception' / 'localization.yaml'
    config.parent.mkdir()
    backend = tmp_path / 'backend.yaml'
    backend.write_text('{}')
    config.write_text(yaml.safe_dump({'sensors': 'onboard', 'fast_lio_config': str(backend)}))
    profile = tmp_path / 'sensors' / 'onboard.yaml'
    profile.parent.mkdir()
    profile.write_text(yaml.safe_dump({'lidar': dict(INPUT, cloud_format=fmt)}))

    launch = Path(__file__).resolve().parents[1] / 'launch' / 'localization.launch.py'
    with patch('launch_ros.actions.Node', dict):
        localization = runpy.run_path(str(launch))['localization']
    context = LaunchContext()
    context.launch_configurations.update(
        config_file=str(config), robot='', sensors='', fast_lio_config='',
        preprocess_blind='0.5', auto_init_on_startup='auto')
    mapping, bridge = localization(context)
    assert mapping['executable'] == 'fastlio_mapping'
    assert bridge['executable'] == 'robot_odom_bridge_node'
    params = mapping['parameters'][1]
    assert params['common.lid_topic'] == '/cloud'
    assert params['common.imu_topic'] == bridge['parameters'][0]['imu_topic'] == '/imu'
    assert params['preprocess.lidar_type'] == expected
    assert params['preprocess.timestamp_unit'] == 3
    assert params['preprocess.scan_line'] == 4
    assert params['preprocess.scan_rate'] == 10
    assert not params['feature_extract_enable']
    assert not params['mapping.extrinsic_est_en']

    other = tmp_path / 'replay.yaml'
    other.write_text(yaml.safe_dump({'lidar': dict(INPUT, imu_topic='/recorded_imu')}))
    context.launch_configurations['sensors'] = str(other)
    mapping, bridge = localization(context)
    assert mapping['parameters'][1]['common.imu_topic'] == '/recorded_imu'
    assert bridge['parameters'][0]['imu_topic'] == '/recorded_imu'


@pytest.mark.parametrize('override', [
    {'cloud_format': 'unknown'}, {'point_time_unit': 'ticks'}, {'cloud_topic': ''},
    {'cloud_format': 'livox_custom', 'point_time_unit': 's'}, {'imu_topic': '/cloud'},
    {'scan_rate': 0}, {'scan_lines': 129}, {'scan_lines': True},
])
def test_bad_inputs(tmp_path, override):
    path = tmp_path / 'source.yaml'
    path.write_text(yaml.safe_dump({'lidar': {**INPUT, **override}}))
    with pytest.raises(ValueError):
        fast_lio_inputs(path)


def test_missing_profile(tmp_path):
    with pytest.raises(ValueError):
        sensor_path(tmp_path / 'localization.yaml', '')
    with pytest.raises(FileNotFoundError):
        fast_lio_inputs(tmp_path / 'missing.yaml')
