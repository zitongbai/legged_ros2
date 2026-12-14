"""Capture paired IMUs or IMU and odometry in their header clocks, or read the same streams from rosbag2."""

import argparse
from datetime import datetime
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation
from solver import (ACC_UNITS, check_observability, fit_window, lever_jacobian, prepare,
                    read_stream, validate_cad)
import yaml


CALIBRATION_ROOT = Path(__file__).resolve().parents[4] / 'work_dirs' / 'calibration'


def run_directory(cad):
    """Group captures by description package, or by filename for standalone templates."""
    robot = next((p.name.removesuffix('_description') for p in cad.absolute().parents
                  if p.name.endswith('_description')), cad.stem)
    if robot in ('', '.', '..'):
        robot = 'custom'
    return CALIBRATION_ROOT / robot / datetime.now().strftime('%Y%m%d_%H%M%S_%f')


def arguments():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--cad', type=Path, required=True, help='Mount and reference IMU YAML')
    parser.add_argument('--input', type=Path, help='rosbag2 directory or recorded NPZ')
    parser.add_argument('--sensors', type=Path, help='Sensor profile YAML for live or bag input')
    parser.add_argument('--robot-imu', help='IMU topic (default /<reference_imu_frame>/data)')
    lidar = parser.add_mutually_exclusive_group()
    lidar.add_argument('--lidar-imu', help='Override sensor profile IMU topic')
    lidar.add_argument('--odom', help='Use lidar odometry in place of lidar IMU')
    parser.add_argument('--odom-child', choices=('lidar_imu', 'lidar_cloud'), default='lidar_imu')
    parser.add_argument('--record', type=Path,
                        help='Override work_dirs/calibration/<robot>/<timestamp>/recording.npz')
    parser.add_argument('--robot-acc-unit', choices=ACC_UNITS)
    parser.add_argument('--lidar-acc-unit', choices=ACC_UNITS)
    return parser


def imu_topics(args, reference):
    robot, lidar = f'/{reference or "imu"}/data', '/livox/imu'
    if args.sensors:
        profile = yaml.safe_load(args.sensors.expanduser().read_text())
        if not isinstance(profile, dict) or not isinstance(profile.get('robot_imu'), dict):
            raise ValueError('Missing robot_imu in sensor profile')
        imu = profile['robot_imu']
        if reference and imu.get('frame_id') != reference:
            raise ValueError(f'Sensor profile must match reference_imu_frame {reference}')
        robot = imu.get('topic')
        source = profile.get('lidar')
        lidar = source.get('imu_topic') if isinstance(source, dict) else None
    topics = [args.robot_imu or robot, args.odom or args.lidar_imu or lidar]
    if not all(isinstance(topic, str) and topic.strip() for topic in topics):
        raise ValueError('Missing robot_imu.topic or lidar.imu_topic in sensor profile')
    if topics[0] == topics[1]:
        raise ValueError('Select distinct robot and lidar sources')
    return topics


class Recorder:
    def __init__(self, args):
        self.args = args
        self.cad = yaml.safe_load(args.cad.read_text())
        validate_cad(self.cad)
        self.reference = self.cad.get('reference_imu_frame')
        self.topics = imu_topics(args, self.reference)
        self.types = ['sensor_msgs/msg/Imu',
                      'nav_msgs/msg/Odometry' if args.odom else 'sensor_msgs/msg/Imu']
        self.reset()
        self.metadata = dict(mount_frame=self.cad['mount_frame'],
                             timestamp_source=self.cad.get('timestamp_source', 'header'),
                             estimate_time_offset=True,
                             source_frame=args.odom_child if args.odom else 'lidar_imu')

        for key in ('robot_acc_unit', 'lidar_acc_unit'):
            self.metadata[key] = getattr(args, key) or self.cad.get(key, 'm_s2')

    def reset(self):
        self.run_dir = run_directory(self.args.cad)
        self.record_path = self.args.record or self.run_dir / 'recording.npz'
        self.rows = [[], []]
        self.frames = ['', '']
        self.previous = None

    def append(self, index, msg):
        odom = index == 1 and self.args.odom
        frame = msg.child_frame_id if odom else msg.header.frame_id
        if index == 0 and self.reference and frame != self.reference:
            raise ValueError(f'Expected reference_imu_frame {self.reference}, got {frame}')
        if not frame or (self.frames[index] and self.frames[index] != frame):
            raise ValueError('Missing or changing input frame')
        self.frames[index] = frame
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        if t <= 0:
            raise ValueError('Missing sensor timestamp')
        if odom:
            q = msg.pose.pose.orientation
            rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
            prev, self.previous = self.previous, (t, rotation)
            if prev is None:
                return
            dt = t - prev[0]
            if dt <= 0:
                raise ValueError('Non-increasing odometry timestamps')
            gyro = (prev[1].inv() * rotation).as_rotvec() / dt
            self.rows[index].append((t - dt / 2, *gyro))
        else:
            v = msg.angular_velocity
            a = msg.linear_acceleration
            self.rows[index].append((t, v.x, v.y, v.z, a.x, a.y, a.z))

    def data(self):
        data = dict(self.metadata)
        if any(self.frames):
            data['frames'] = np.array(self.frames)
        for name, rows in zip(('robot', 'lidar'), self.rows):
            samples = np.asarray(rows) if rows else np.empty((0, 7))
            data[name + '_gyro'] = samples[:, :4]
            data[name + '_imu'] = samples if samples.shape[1] == 7 else np.empty((0, 7))
        return data

    def open(self, on_message=None):
        if self.args.input and self.args.input.suffix == '.npz':
            with np.load(self.args.input, allow_pickle=False) as data:
                validate_cad(self.cad, data)
                if 'timestamp_source' in data:
                    self.metadata['timestamp_source'] = str(data['timestamp_source'])
                self.frames = data['frames'].tolist() if 'frames' in data else ['', '']
                for i, name in enumerate(('robot', 'lidar')):
                    key = name + '_acc_unit'
                    if key in data and not getattr(self.args, key):
                        self.metadata[key] = str(data[key])
                    imu = data.get(name + '_imu')
                    samples = imu if imu is not None and len(imu) else data[name + '_gyro']
                    self.rows[i] = samples.tolist()
                self.metadata['source_frame'] = str(data.get('source_frame', 'lidar_imu'))
            return

        from rosidl_runtime_py.utilities import get_message
        types = [get_message(key) for key in self.types]
        if self.args.input:
            import rosbag2_py
            from rclpy.serialization import deserialize_message
            reader = rosbag2_py.SequentialReader()
            reader.open(rosbag2_py.StorageOptions(uri=str(self.args.input), storage_id=''),
                        rosbag2_py.ConverterOptions('', ''))
            found = {t.name: t.type for t in reader.get_all_topics_and_types()}
            if [found.get(t) for t in self.topics] != self.types:
                raise ValueError(f'Missing or incompatible topics: {self.topics}')
            reader.set_filter(rosbag2_py.StorageFilter(topics=self.topics))
            while reader.has_next():
                topic, raw, _ = reader.read_next()
                i = self.topics.index(topic)
                self.append(i, deserialize_message(raw, types[i]))
            return

        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        rclpy.init(args=[])
        self.node = rclpy.create_node('calibration_recorder')
        # A five-message sensor queue only covers ~5 ms at the torso IMU rate.
        qos = QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT)
        receive = on_message or self.append
        for i, topic in enumerate(self.topics):
            self.node.create_subscription(types[i], topic, lambda msg, k=i: receive(k, msg), qos)

    def spin(self):
        import rclpy
        rclpy.spin_once(self.node, timeout_sec=.02)

    def save(self, data=None):
        if self.record_path.suffix != '.npz':
            raise ValueError('Use .npz for raw data')
        self.record_path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(self.record_path, **(self.data() if data is None else data))
        print(f'Recording saved to {self.record_path.resolve()}', flush=True)


def energy(samples):
    if len(samples) < 2:
        return [0.] * 3
    return np.trapz(samples[:, 1:4] ** 2, samples[:, 0], axis=0).tolist()


def motion_preview(streams, metadata, dual):
    """Use the solver's overlap and filtering, without running a fit during capture."""
    grid, filtered, step, _ = prepare([samples[:, :4] for samples in streams])
    use = fit_window(grid)
    # A single tilted axis can light up all three components. Check for a second
    # independent direction on BOTH sensors, removing constant rate and gyro bias.
    matrices = []
    for omega in filtered:
        rates = omega[use]
        centered = rates - rates.mean(axis=0)
        matrices.append((centered.T @ centered) * step)
    info = dict(energy=np.diag(matrices[0]).tolist(),
                second_energy=float(min(np.linalg.eigvalsh(m)[1] for m in matrices)),
                observability=None, acceleration_error=None)
    if dual:
        for name, samples in zip(('robot', 'lidar'), streams):
            try:
                read_stream({name + '_imu': samples}, metadata, name, False)
            except ValueError as exc:
                info['acceleration_error'] = str(exc)
                return info
        info['observability'] = check_observability(lever_jacobian(filtered[0], step)[use])
    return info


if __name__ == '__main__':
    parser = arguments()
    parser.add_argument('--seconds', type=float, default=30.)
    args = parser.parse_args()
    recorder = Recorder(args)
    recorder.open()
    if not args.input:
        until = time.monotonic() + args.seconds
        while time.monotonic() < until:
            recorder.spin()
    if not all(recorder.rows):
        raise SystemExit('Missing input stream')
    recorder.save()
    print('Axis energy', energy(recorder.data()['robot_gyro']))
