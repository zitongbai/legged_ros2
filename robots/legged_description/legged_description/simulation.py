"""Start an isolated simulation transport with the robot's normal controllers."""

from pathlib import Path
from xml.etree import ElementTree

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from legged_description.controllers import controller_layers, goal_manager
from legged_description.bringup import calibration_arg, defaults, include, share
import xacro
import yaml


PLUGIN = 'legged_sim_hardware/SimSystemInterface'


def _stop_once(reason):
    # SIGINT already schedules shutdown. Do not tear down launch_ros twice.
    def exited(_event, context):
        return [] if context.is_shutdown else [Shutdown(reason=reason)]
    return exited


def _nodes(context, package):
    root = share(package)
    config = Path(LaunchConfiguration('config_file').perform(context)).expanduser().absolute()
    settings = yaml.safe_load(config.read_text())
    io = settings.get('ros', {})
    sim_time = io.get('publish_clock', settings['sim'].get('publish_clock', False))
    scene = LaunchConfiguration('scene').perform(context)
    if scene and not scene.startswith('package://'):
        if Path(scene).name == scene and not scene.endswith('.xml'):
            filename = f'arena_{scene}.xml'
            local = root / 'mjcf/scenes' / filename
            common = share('legged_mujoco_sim') / 'scenes' / filename
            path = local if local.is_file() else common
            if not path.is_file():
                raise FileNotFoundError(f'Missing MJCF scene: tried {local} and {common}')
        else:
            path = Path(scene).expanduser().absolute()
            if not path.is_file():
                raise FileNotFoundError(f'Missing MJCF scene: {path}')
        scene = str(path)
    perception = LaunchConfiguration('perception').perform(context)
    if not perception:
        sensors = settings.get('sensors', {})
        scan = sensors.get('height_scanner', {}).get('enabled', False)
        raw = sensors.get('lidar', {}).get('enabled', False)
        if not isinstance(scan, bool) or not isinstance(raw, bool):
            raise ValueError('Sensor enabled flags must be boolean')
        if scan and raw:
            perception = 'both'
        elif scan:
            perception = 'height_scan'
        else:
            perception = 'lidar' if raw else 'none'
    mapping = IfCondition(LaunchConfiguration('mapping')).evaluate(context)
    if mapping and perception not in ('lidar', 'both'):
        raise ValueError('mapping requires perception:=lidar or both')
    show_scan = LaunchConfiguration('show_height_scan').perform(context)
    if show_scan:
        show_scan = show_scan == 'true'
    else:
        show_scan = settings.get('studio', {}).get('show_height_scan', False)
        if not isinstance(show_scan, bool):
            raise ValueError('studio.show_height_scan must be boolean')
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
    layers, _, spawners = controller_layers(directory, 'rl')
    headless = IfCondition(LaunchConfiguration('headless')).evaluate(context)
    studio_control = not headless and IfCondition(
        LaunchConfiguration('studio_teleop')).evaluate(context)
    nodes = [
        Node(
            package='legged_mujoco_sim',
            executable='legged_mujoco_sim',
            arguments=['--headless'] if headless else [],
            parameters=[{
                'config_file': str(config),
                'scene': ParameterValue(scene, value_type=str),
                'perception': ParameterValue(perception, value_type=str),
                'show_height_scan': show_scan,
                'studio_teleop': studio_control,
                'lidar_extrinsics_file': LaunchConfiguration('lidar_extrinsics_file'),
            }],
            output='screen',
            on_exit=_stop_once('Simulator exited'),
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[params, *map(str, layers)],
            output='screen',
            remappings=[('~/robot_description', '/robot_description')],
            on_exit=_stop_once('Controller manager exited'),
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[params, {'publish_frequency': 100.0}],
        ),
    ]
    if studio_control:
        keyboard = yaml.safe_load((root / 'config/keyboard_teleop.yaml').read_text())
        profile = keyboard['/**/keyboard_teleop']['ros__parameters']
        profile['controller_bindings'] = {
            name: ParameterValue(key, value_type=str)
            for name, key in profile['controller_bindings'].items()
        }
        nodes.append(Node(
            package='legged_teleop', executable='studio_teleop',
            parameters=[profile, {'use_sim_time': sim_time,
                                  'localization_mapping': mapping}],
            output='screen',
        ))
    if mapping:
        profile = str((config.parent / io['sensor_config']).resolve())
        for entry in ('localization', 'elevation'):
            args = {
                'config_file': str(root / 'config/perception' / f'{entry}.yaml'),
                'use_sim_time': str(sim_time).lower(),
                'single_threaded': 'true',
            }
            if entry == 'localization':
                args['use_rviz'] = 'false'
                args['sensors'] = profile
                args['sim_lidar_calibration'] = LaunchConfiguration('lidar_extrinsics_file')
            else:
                args['use_rviz'] = LaunchConfiguration('use_rviz')
            nodes.append(GroupAction([include(package, entry, **args)]))
    nodes.extend(goal_manager(directory, sim_time=sim_time))
    return nodes + spawners


def bringup_sim(package):
    return LaunchDescription(
        [
            DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('studio_teleop', default_value='true',
                                  choices=['true', 'false'],
                                  description='Use Studio controls instead of an external teleop'),
            DeclareLaunchArgument(
                'config_file', default_value=str(share(package) / 'config/sim/mujoco.yaml')
            ),
            DeclareLaunchArgument('scene', default_value='',
                                  description='Scene name, MJCF path or package URI'),
            DeclareLaunchArgument('perception', default_value='',
                                  choices=['', 'none', 'height_scan', 'lidar', 'both']),
            DeclareLaunchArgument('mapping', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('show_height_scan', default_value='',
                                  choices=['', 'true', 'false'],
                                  description='Show ground truth samples in Studio (H to toggle)'),
            DeclareLaunchArgument('use_rviz', default_value='false', choices=['true', 'false'],
                                  description='Open RViz for the LiDAR mapping pipeline'),
            DeclareLaunchArgument('rviz_config',
                                  default_value=str(share(package) / 'rviz2/elevation.rviz')),
            calibration_arg(package),
            OpaqueFunction(function=_nodes, args=[package]),
        ]
    )
