"""Shared startup for Unitree description packages."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def make_nodes(context):
    robot = LaunchConfiguration('robot').perform(context)
    mode = LaunchConfiguration('mode').perform(context)
    share = Path(get_package_share_directory(robot + '_description'))
    model = 'robot.xacro' if robot == 'go2' else 'g1_29dof_rev_1_0.urdf.xacro'
    config = share / 'config' / 'ros2_control' / (mode + '.yaml')
    write = LaunchConfiguration('enable_lowlevel_write')
    calibration = LaunchConfiguration('lidar_extrinsics_file').perform(context)
    if not calibration:
        calibration = str(share / 'config/calibration/lidar_extrinsics.yaml')
    description = {'robot_description': ParameterValue(Command([
        'xacro ', str(share / 'urdf' / model), ' enable_lowlevel_write:=', write,
        ' lidar_extrinsics_file:=', calibration,
    ]), value_type=str)}
    nodes = [
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[description, str(config)], output='screen',
             remappings=[('~/robot_description', '/robot_description')]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[description, {'publish_frequency': 100.0}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(share / 'rviz2' / (robot + '.rviz'))],
             condition=IfCondition(LaunchConfiguration('use_rviz'))),
        Node(package='rqt_controller_manager', executable='rqt_controller_manager',
             condition=IfCondition(LaunchConfiguration('use_rqt_cm'))),
    ]
    if mode != 'broadcasters_only' and IfCondition(
            LaunchConfiguration('enable_teleop')).evaluate(context):
        with (share / 'config' / 'joystick_teleop.yaml').open() as stream:
            params = yaml.safe_load(stream)['legged_teleop_node']['ros__parameters']
        if mode == 'static':
            params['controller_bindings'].pop('rl_controller', None)
        nodes.extend([
            Node(package='legged_unitree_hardware', executable=robot + '_joy_bridge_node'),
            Node(package='legged_ros2_control', executable='legged_teleop_node',
                 parameters=[params]),
        ])
    with config.open() as stream:
        controllers = yaml.safe_load(stream)['controller_manager']['ros__parameters']
    for name, value in controllers.items():
        if isinstance(value, dict) and 'type' in value:
            args = [name, '-c', '/controller_manager']
            if not name.endswith('_broadcaster'):
                args.append('--inactive')
            nodes.append(Node(package='controller_manager', executable='spawner', arguments=args))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', choices=['go2', 'g1']),
        DeclareLaunchArgument('mode', choices=['rl', 'static', 'broadcasters_only']),
        DeclareLaunchArgument('enable_lowlevel_write', default_value='false'),
        DeclareLaunchArgument('enable_teleop', default_value='true',
                              description='Start the Unitree Joy bridge and teleop node'),
        DeclareLaunchArgument('lidar_extrinsics_file', default_value=''),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('use_rqt_cm', default_value='false'),
        OpaqueFunction(function=make_nodes),
    ])
