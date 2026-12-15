"""Run FAST-LIO and the odometry bridge on already published sensor topics."""

from pathlib import Path
import signal

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.ros_adapters import get_ros_node
from legged_mapping.lidar_input import fast_lio_inputs
from scipy.spatial.transform import Rotation
from std_msgs.msg import Empty
import yaml


def localization(context):
    path = Path(LaunchConfiguration('config_file').perform(context)).expanduser().absolute()
    if not path.is_file():
        raise FileNotFoundError(f'Missing localization configuration: {path}')
    cfg = yaml.safe_load(path.read_text())
    if not isinstance(cfg, dict):
        raise ValueError(f'{path}: expected a localization mapping')
    sensors = Path(LaunchConfiguration('sensors').perform(context)).expanduser().absolute()
    if not sensors.is_file():
        raise FileNotFoundError(f'Missing sensor profile: {sensors}')
    inputs = fast_lio_inputs(sensors)
    calibration = LaunchConfiguration('sim_lidar_calibration', default='').perform(context)
    if calibration:
        transform = yaml.safe_load(Path(calibration).read_text())['lidar_imu_to_cloud']
        inputs['mapping.extrinsic_T'] = [float(v) for v in transform['xyz']]
        rotation = Rotation.from_euler('xyz', transform['rpy']).as_matrix()
        inputs['mapping.extrinsic_R'] = rotation.flatten().tolist()
    bridge = {'config_file': str(path), 'imu_topic': inputs['common.imu_topic']}
    auto = LaunchConfiguration('auto_init_on_startup').perform(context).lower()
    if auto not in ('auto', ''):
        if auto not in ('true', 'false'):
            raise ValueError('auto_init_on_startup must be auto, true or false')
        bridge['auto_init_on_startup'] = auto == 'true'
    override = LaunchConfiguration('fast_lio_config').perform(context)
    filename = override or cfg.get('fast_lio_config')
    if not filename:
        raise ValueError(f'{path}: missing fast_lio_config')
    config = Path(filename).expanduser()
    if not config.is_absolute() and len(config.parts) == 1:
        local = path.parent / config
        config = (local if local.is_file() else
                  Path(get_package_share_directory('fast_lio')) / 'config' / config)
    if not config.is_file():
        raise FileNotFoundError(f'Missing FAST-LIO config: {config}')
    blind = ParameterValue(LaunchConfiguration('preprocess_blind'), value_type=float)
    enabled = cfg.get('enable_imu_propagation', False)
    setting = LaunchConfiguration('enable_imu_propagation', default='auto').perform(context)
    if setting != 'auto':
        enabled = setting == 'true'
    if not isinstance(enabled, bool):
        raise ValueError('enable_imu_propagation must be boolean')
    bridge['enable_imu_propagation'] = enabled
    managed = bool(calibration)
    nodes = [
        Node(package='fast_lio', executable='fastlio_mapping', respawn=managed, respawn_delay=0.3,
             parameters=[str(config), {**inputs, 'mapping.extrinsic_est_en': False,
                                       'pcd_save.pcd_save_en': False,
                                       'preprocess.blind': blind,
                                       'publish.scan_bodyframe_pub_en': True}]),
        Node(package='legged_mapping', executable='robot_odom_bridge_node', parameters=[bridge]),
    ]
    if enabled:
        nodes.append(Node(package='fast_lio', executable='imu_propagator_node',
                          respawn=managed, respawn_delay=0.3,
                          parameters=[str(config), inputs]))
    if managed:
        # FAST-LIO has no reset service. Only restart the two estimator actions
        # owned by this simulation launch, after the bridge invalidates odometry.
        estimators = [nodes[0], *nodes[2:]]

        def restart(_msg):
            if context.is_shutdown:
                return
            event = SignalProcess(
                signal_number=signal.SIGINT,
                process_matcher=lambda p: p in estimators and p.process_details is not None)
            context.asyncio_loop.call_soon_threadsafe(context.emit_event_sync, event)

        get_ros_node(context).create_subscription(
            Empty, '/robot_odom_bridge/odom_reset', restart, 1)
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_file', description='Localization YAML path'),
        DeclareLaunchArgument('sensors', description='Sensor profile YAML path'),
        DeclareLaunchArgument('auto_init_on_startup', default_value='auto'),
        DeclareLaunchArgument('enable_imu_propagation', default_value='auto',
                              choices=['auto', 'true', 'false']),
        DeclareLaunchArgument('fast_lio_config', default_value=''),
        DeclareLaunchArgument('preprocess_blind', default_value='0.5'),
        OpaqueFunction(function=localization),
    ])
