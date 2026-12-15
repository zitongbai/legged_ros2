"""Launch the interactive keyboard with a caller-provided ROS parameter file."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def keyboard(context):
    config = Path(LaunchConfiguration('config_file').perform(context)).expanduser().absolute()
    if not config.is_file():
        raise FileNotFoundError(f'Missing keyboard configuration: {config}')
    parameters = [str(config)]
    timeout = LaunchConfiguration('key_timeout_s')
    if timeout.perform(context):
        parameters.append({'key_timeout_s': ParameterValue(timeout, value_type=float)})
    for name in ('language', 'input_mode'):
        value = LaunchConfiguration(name).perform(context)
        if value:
            parameters.append({name: ParameterValue(value, value_type=str)})
    return [Node(package='legged_teleop', executable='keyboard_teleop',
                 parameters=parameters, output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_file', description='Keyboard ROS parameter YAML path'),
        DeclareLaunchArgument('language', default_value='', choices=['', 'en', 'zh'],
                              description='Panel language (Tab switches while running)'),
        DeclareLaunchArgument('input_mode', default_value='', choices=['', 'auto', 'terminal'],
                              description='Local release detection or per-key timeouts'),
        DeclareLaunchArgument('key_timeout_s', default_value='',
                              description='Override key timeout'),
        OpaqueFunction(function=keyboard),
    ])
