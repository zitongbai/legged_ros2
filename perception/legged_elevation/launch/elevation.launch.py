"""Attach the CUDA venv only to the height scan process."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def elevation(context):
    config = Path(LaunchConfiguration('config_file').perform(context)).expanduser().absolute()
    if not config.is_file():
        raise FileNotFoundError(f'Missing elevation configuration: {config}')
    venv = Path(LaunchConfiguration('venv_path').perform(context)).expanduser().resolve()
    site = venv / 'lib/python3.10/site-packages'
    if not (site / 'elevation_mapping_cupy').is_dir():
        raise RuntimeError(f'Run scripts/setup/elevation_venv.sh for {venv}')
    env = {
        'PYTHONPATH': os.pathsep.join([str(site), os.getenv('PYTHONPATH', '')]),
        'PYTHONNOUSERSITE': '1',
    }
    nv = site / 'nvidia'
    if (nv / 'cuda_nvrtc').is_dir():
        env['CUDA_PATH'] = str(nv / 'cuda_runtime')
        env['LD_LIBRARY_PATH'] = os.pathsep.join([
            str(nv / 'cuda_nvrtc/lib'), str(nv / 'cuda_runtime/lib'),
            os.getenv('LD_LIBRARY_PATH', '')])
    parameters = [str(config)]
    for key, kind in [('sampling_mode', str), ('max_sample_rate_hz', float)]:
        option = LaunchConfiguration(key, default='')
        if option.perform(context):
            parameters.append({key: ParameterValue(option, value_type=kind)})
    debug = LaunchConfiguration('publish_debug_cloud')
    if debug.perform(context):
        parameters.append({'publish_debug_cloud': ParameterValue(debug, value_type=bool)})
    return [Node(package='legged_elevation', executable='elevation_height_scan_node',
                 parameters=parameters, additional_env=env, output='screen')]


def generate_launch_description():
    prefix = Path(get_package_prefix('legged_elevation'))
    install = prefix.parent if prefix.name == 'legged_elevation' else prefix
    default = os.getenv('LEGGED_ELEVATION_VENV') or str(install.parent / '.venv_elevation')
    return LaunchDescription([
        DeclareLaunchArgument('venv_path', default_value=default),
        DeclareLaunchArgument('config_file', description='Elevation ROS parameter YAML path'),
        DeclareLaunchArgument('sampling_mode', default_value='', choices=['', 'on_scan', 'on_pose']),
        DeclareLaunchArgument('max_sample_rate_hz', default_value=''),
        DeclareLaunchArgument('publish_debug_cloud', default_value=''),
        OpaqueFunction(function=elevation),
    ])
