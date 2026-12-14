"""Dry-run robot launch files with all process execution intercepted."""

import json
from pathlib import Path
from unittest.mock import patch

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import pytest
import yaml


ADAPTER = 'g1_secondary_imu_node'
DRIVER = 'livox_ros_driver2_node'


@pytest.mark.parametrize('package, entry, args, expected', [
    ('g1_description', 'sensors', {}, [ADAPTER, DRIVER]),
    ('g1_description', 'sensors', {'sensors': 'unitree'}, [ADAPTER]),
    ('g1_description', 'sensors', {'sensors': 'livox'}, [ADAPTER, DRIVER]),
    ('go2_description', 'sensors', {}, [DRIVER]),
    ('legged_mapping', 'lidar', {'robot': 'g1'}, [DRIVER]),
    ('legged_mapping', 'lidar', {'robot': 'go2'}, [DRIVER]),
])
def test_launch_plan(package, entry, args, expected):
    nodes = []

    def inspect(node, context):
        nodes.append(node.node_executable)
        if node.node_executable == DRIVER:
            directory = Path(context.launch_configurations['sensor_dir'])
            config = json.loads((directory / 'MID360_config.json').read_text())
            device, = config['lidar_configs']
            robot = args.get('robot', package.removesuffix('_description'))
            assert directory.parents[1].name == robot + '_description'
            assert device['ip'] == {'g1': '192.168.123.120', 'go2': '192.168.123.20'}[robot]
            assert not any(device['extrinsic_parameter'].values())

    launch = Path(get_package_share_directory(package)) / 'launch' / f'{entry}.launch.py'
    service = LaunchService()
    service.include_launch_description(LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(launch)), launch_arguments=args.items())]))
    with patch.object(Node, 'execute', inspect), \
            patch.object(ExecuteProcess, 'execute', side_effect=AssertionError):
        assert service.run() == 0
    assert nodes == expected


def test_g1_default_localization_uses_local_livox():
    config = Path(get_package_share_directory('g1_description')) / 'config'
    profile = yaml.safe_load((config / 'perception/localization.yaml').read_text())['sensors']
    assert profile == 'livox'
    lidar = yaml.safe_load((config / 'sensors' / f'{profile}.yaml').read_text())['lidar']
    assert lidar['cloud_topic'] == '/livox/lidar'
    assert lidar['imu_topic'] == '/livox/imu'
    assert lidar['cloud_format'] == 'livox_custom'
