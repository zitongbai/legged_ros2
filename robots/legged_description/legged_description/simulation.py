"""Start an isolated simulation transport with the robot's normal controllers."""

from pathlib import Path
from xml.etree import ElementTree

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from legged_description.launch import calibration_arg, defaults, share
import xacro
import yaml


PLUGIN = 'legged_sim_hardware/SimSystemInterface'


def _nodes(context, package):
    root = share(package)
    config = Path(LaunchConfiguration('config_file').perform(context)).expanduser().absolute()
    settings = yaml.safe_load(config.read_text())
    sim_time = settings['sim'].get('publish_clock', False)
    if not isinstance(sim_time, bool):
        raise ValueError('publish_clock must be boolean')
    description = xacro.process_file(
        str(root / 'urdf' / defaults(package)['description_file']),
        mappings={
            'hardware_plugin': PLUGIN,
            'enable_lowlevel_write': 'true',
            'lidar_extrinsics_file': LaunchConfiguration('lidar_extrinsics_file').perform(
                context
            ),
        },
    )
    xml = ElementTree.fromstring(description.toxml())
    hardware = xml.findall('ros2_control/hardware')
    if len(hardware) != 1 or hardware[0].findtext('plugin') != PLUGIN:
        raise ValueError('Simulation requires exactly one SimSystemInterface')
    ElementTree.SubElement(hardware[0], 'param', name='use_sim_time').text = str(sim_time).lower()
    robot = settings['robot']
    joints = [j.attrib['name'] for j in xml.findall('ros2_control/joint')]
    sensors = {s.attrib['name'] for s in xml.findall('ros2_control/sensor')}
    if sorted(joints) != sorted(robot['joint_names']) or not sensors.issubset(
        {i['name'] for i in robot['imus']}
    ):
        raise ValueError('Simulation joint or IMU names do not match ros2_control')
    params = {
        'robot_description': ParameterValue(
            ElementTree.tostring(xml, encoding='unicode'), value_type=str
        ),
        'use_sim_time': sim_time,
    }
    directory = root / 'config/ros2_control'
    layers = [directory / (key + '.yaml') for key in ('broadcasters', 'static', 'rl')]
    headless = IfCondition(LaunchConfiguration('headless')).evaluate(context)
    nodes = [
        Node(
            package='legged_mujoco_sim',
            executable='legged_mujoco_sim',
            arguments=['--headless'] if headless else [],
            parameters=[{'config_file': str(config)}],
            output='screen',
            on_exit=Shutdown(reason='Simulator exited'),
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[params, *map(str, layers)],
            output='screen',
            remappings=[('~/robot_description', '/robot_description')],
            on_exit=Shutdown(reason='Controller manager exited'),
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[params, {'publish_frequency': 100.0}],
        ),
    ]
    seen = set()
    for path in layers:
        controllers = yaml.safe_load(path.read_text())['controller_manager']['ros__parameters']
        for name, cfg in controllers.items():
            if not isinstance(cfg, dict) or 'type' not in cfg:
                continue
            if name in seen:
                raise ValueError(f'Duplicate controller {name}')
            seen.add(name)
            args = [name, '-c', '/controller_manager']
            if not name.endswith('_broadcaster'):
                args.append('--inactive')
            nodes.append(Node(package='controller_manager', executable='spawner', arguments=args))
    return nodes


def bringup_sim(package):
    return LaunchDescription(
        [
            DeclareLaunchArgument('headless', default_value='true', choices=['true', 'false']),
            DeclareLaunchArgument(
                'config_file', default_value=str(share(package) / 'config/sim/mujoco.yaml')
            ),
            calibration_arg(package),
            OpaqueFunction(function=_nodes, args=[package]),
        ]
    )
