"""Shared startup for Unitree description packages."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml


CONFIG_FILES = {
    'broadcasters_only': ('broadcasters.yaml',),
    'static': ('broadcasters.yaml', 'static.yaml'),
    'rl': ('broadcasters.yaml', 'static.yaml', 'rl.yaml'),
}


def controller_names(configs):
    """Discover spawners without merging ROS parameters in Python."""
    names = {}
    for config in configs:
        params = yaml.safe_load(config.read_text())['controller_manager']['ros__parameters']
        for name, value in params.items():
            if not isinstance(value, dict) or 'type' not in value:
                continue
            if name in names:
                raise ValueError(f'Duplicate controller {name} in {names[name]} and {config}')
            names[name] = config
    return list(names)


def make_nodes(context):
    mode = LaunchConfiguration('mode').perform(context)
    write = LaunchConfiguration('enable_lowlevel_write', default='false').perform(context)
    if mode == 'broadcasters_only' and write != 'false':
        raise ValueError('Broadcasters are read-only. Remove enable_lowlevel_write.')
    if write not in ('true', 'false'):
        raise ValueError('enable_lowlevel_write must be true or false')
    directory = Path(LaunchConfiguration('controllers_dir').perform(context))
    configs = [directory / filename for filename in CONFIG_FILES[mode]]
    controllers = controller_names(configs)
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
    if mode == 'rl' and source == 'cmd_vel':
        profile = directory.parent / 'goal_teleop.yaml'
        nodes.append(Node(package='legged_teleop', executable='velocity_to_goal_node',
                          parameters=[str(profile)] if profile.exists() else []))
    if mode != 'broadcasters_only' and IfCondition(
            LaunchConfiguration('enable_teleop', default='true')).evaluate(context):
        with Path(LaunchConfiguration('teleop_file').perform(context)).open() as stream:
            params = yaml.safe_load(stream)['joystick_teleop_node']['ros__parameters']
        params['controller_bindings'] = {
            name: slot for name, slot in params['controller_bindings'].items()
            if name == 'off' or (name in controllers and not name.endswith('_broadcaster'))}
        nodes.extend([
            Node(package='legged_unitree_hardware', executable=LaunchConfiguration('joy_bridge')),
            Node(package='legged_teleop', executable='joystick_teleop_node',
                 parameters=[params]),
        ])
    for name in controllers:
        args = [name, '-c', '/controller_manager']
        if not name.endswith('_broadcaster'):
            args.append('--inactive')
        nodes.append(Node(package='controller_manager', executable='spawner', arguments=args))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', choices=list(CONFIG_FILES)),
        DeclareLaunchArgument('goal_source', default_value='pose', choices=['pose', 'cmd_vel']),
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
