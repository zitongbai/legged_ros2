"""Shared startup for Unitree description packages."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from legged_description.controllers import controller_layers, goal_adapter, goal_argument, LAYERS
import xacro
import yaml


def make_nodes(context):
    mode = LaunchConfiguration('mode').perform(context)
    write = LaunchConfiguration('enable_lowlevel_write', default='false').perform(context)
    if mode == 'broadcasters_only' and write != 'false':
        raise ValueError('Broadcasters are read-only. Remove enable_lowlevel_write.')
    if write not in ('true', 'false'):
        raise ValueError('enable_lowlevel_write must be true or false')
    directory = Path(LaunchConfiguration('controllers_dir').perform(context))
    configs, motion, spawners = controller_layers(directory, mode)
    calibration = Path(LaunchConfiguration('lidar_extrinsics_file').perform(context)).expanduser()
    model = xacro.process_file(LaunchConfiguration('model_file').perform(context), mappings={
        'enable_lowlevel_write': write, 'lidar_extrinsics_file': str(calibration.absolute()),
    })
    description = {'robot_description': ParameterValue(model.toxml(), value_type=str)}
    source = LaunchConfiguration('goal_source', default='pose').perform(context)
    control = description.copy()
    if mode == 'rl':
        control['goal_source'] = source
    nodes = [
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[control, *map(str, configs)], output='screen',
             remappings=[('~/robot_description', '/robot_description')]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[description, {'publish_frequency': 100.0}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', LaunchConfiguration('rviz_config')],
             condition=IfCondition(LaunchConfiguration('use_rviz'))),
        Node(package='rqt_controller_manager', executable='rqt_controller_manager',
             condition=IfCondition(LaunchConfiguration('use_rqt_cm'))),
    ]
    if mode == 'rl':
        nodes.extend(goal_adapter(directory, source))
    if mode != 'broadcasters_only' and IfCondition(
            LaunchConfiguration('enable_teleop', default='true')).evaluate(context):
        with Path(LaunchConfiguration('teleop_file').perform(context)).open() as stream:
            params = yaml.safe_load(stream)['joystick_teleop_node']['ros__parameters']
        params['controller_bindings'] = {
            name: slot for name, slot in params['controller_bindings'].items()
            if name == 'off' or name in motion}
        if mode != 'rl':
            params.pop('perception_controllers', None)
        nodes.extend([
            Node(package='legged_unitree_hardware', executable=LaunchConfiguration('joy_bridge')),
            Node(package='legged_teleop', executable='joystick_teleop_node',
                 parameters=[params]),
        ])
    return nodes + spawners


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', choices=list(LAYERS)),
        goal_argument(),
        DeclareLaunchArgument('model_file'),
        DeclareLaunchArgument('controllers_dir'),
        DeclareLaunchArgument('joy_bridge'),
        DeclareLaunchArgument('teleop_file'),
        DeclareLaunchArgument('lidar_extrinsics_file'),
        DeclareLaunchArgument('rviz_config'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('use_rqt_cm', default_value='false'),
        OpaqueFunction(function=make_nodes),
    ])
