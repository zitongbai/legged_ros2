"""Compare URDF and MJCF, sample real terrain geometry and check simulation launch."""

from collections import defaultdict
from pathlib import Path
import subprocess
import os
import pytest
import xacro
from legged_description.bringup import defaults, share
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope='module')
def probe(tmp_path_factory):
    runtime = Path(os.getenv('MUJOCO4_ROOT', ROOT / 'third_party/mujoco-4.1.0')).resolve()
    if not (runtime / 'lib/libmujoco.so').is_file():
        pytest.skip('Optional MuJoCo 4 runtime not installed')
    exe = tmp_path_factory.mktemp('mujoco') / 'probe'
    subprocess.run(
        [
            'g++',
            '-std=c++17',
            '-Wall',
            '-Wextra',
            '-Werror',
            str(ROOT / 'test/mujoco_probe.cpp'),
            '-I' + str(runtime / 'include'),
            '-L' + str(runtime / 'lib'),
            '-Wl,-rpath,' + str(runtime / 'lib'),
            '-lmujoco',
            '-o',
            str(exe),
        ],
        check=True,
    )
    return exe


def xyz(s):
    return np.array(list(map(float, s.split())))


def transform(p, rot):
    a = np.eye(4)
    a[:3, :3] = rot
    a[:3, 3] = p
    return a


def urdf_frame(node):
    el = node.find('origin')
    if el is None:
        return np.eye(4)
    rpy = xyz(el.get('rpy', '0 0 0'))
    return transform(
        xyz(el.get('xyz', '0 0 0')), Rotation.from_euler('ZYX', rpy[::-1]).as_matrix()
    )


def test_fk_and_limits(package, probe):
    folder = share(package)
    robot = package.removesuffix('_description')
    urdf = folder / 'urdf' / defaults(package)['description_file']
    root = ET.fromstring(xacro.process_file(str(urdf)).toxml())
    params = yaml.safe_load((folder / 'config/ros2_control/rl.yaml').read_text())
    uri = params[defaults(package)['default_rl_controller']]['ros__parameters']['policy_config_path']
    policy = yaml.safe_load((folder / uri.removeprefix(f'package://{package}/')).read_text())[
        'robot'
    ]
    config = yaml.safe_load((folder / 'config/perception/localization.yaml').read_text())
    names = policy['joint_names']
    joints = root.findall('joint')
    limits = {
        j.get('name'): [float(j.find('limit').get(x)) for x in ['lower', 'upper', 'effort']]
        for j in joints
        if j.get('type') == 'revolute'
    }
    assert set(limits) == set(names)
    offsets = {j.get('name'): urdf_frame(j) for j in joints}
    masses = [
        (
            link.get('name'),
            float(link.find('inertial/mass').get('value')),
            urdf_frame(link.find('inertial'))[:, 3],
        )
        for link in root.findall('link')
        if link.find('inertial') is not None
    ]
    total = sum(m for _, m, _ in masses)
    contacts = {
        f'{foot["frame"]}_contact_{i}': (foot['frame'], np.array([*point, 1]), foot['radius'])
        for foot in config['feet']
        for i, point in enumerate(foot['contact_points'])
    }
    base = config['root_frame']
    rng = np.random.default_rng(9029)
    lo, hi, _ = np.array([limits[n] for n in names]).T
    cases = [np.zeros(len(names)), np.array(policy['default_joint_pos'])]
    cases.extend(rng.uniform(lo, hi) for _ in range(100))
    commands = [' '.join(names)]
    reference = []
    for k, q in enumerate(cases):
        p = rng.uniform(-1, 1, 3) if k >= 2 else [0, 0, 1]
        rot = Rotation.random(random_state=rng) if k >= 2 else Rotation.identity()
        data = [k, *p, *np.roll(rot.as_quat(), 1), *q]
        commands.append(' '.join(map(str, data)))
        frames = {base: transform(p, rot.as_matrix())}
        angles = dict(zip(names, q))
        pending = list(joints)
        while pending:
            old = len(pending)
            for j in pending.copy():
                parent = j.find('parent').get('link')
                if parent not in frames:
                    continue
                key = j.get('name')
                t = frames[parent] @ offsets[key]
                if key in angles:
                    axis = xyz(j.find('axis').get('xyz'))
                    t[:3, :3] = t[:3, :3] @ Rotation.from_rotvec(angles[key] * axis).as_matrix()
                frames[j.find('child').get('link')] = t
                pending.remove(j)
            assert old > len(pending)
        reference.append(frames)
    model = folder / 'mjcf/robot.xml'
    mjcf = ET.parse(model)
    for joint in mjcf.findall('.//joint[@axis]'):
        if robot == 'g1':
            assert float(joint.get('armature')) == 0.01
    key = mjcf.find("keyframe/key[@name='policy_pose']")
    order = [
        j.get('name') for j in mjcf.find('worldbody').iter('joint') if j.get('type') != 'free'
    ]
    targets = dict(zip(names, policy['default_joint_pos'], strict=True))
    np.testing.assert_allclose(xyz(key.get('qpos'))[7:], [targets[n] for n in order], atol=1e-9)
    output = subprocess.run(
        [str(probe), str(model)],
        input='\n'.join(commands) + '\n',
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    errors = defaultdict(float)
    count = defaultdict(int)
    checked = set()
    for line in output.splitlines():
        tag, key, *args = line.split()
        if tag == 'MODEL':
            assert key.startswith('4.') and int(args[0]) == len(names)
            mass = float(args[1])
            continue
        if tag == 'LIMIT':
            assert key == args[0] and args[1:4] == ['1'] * 3
            a, b, e = limits[key]
            assert np.allclose(
                list(map(float, args[4:])), [a, b, -e, e, -e, e], rtol=0, atol=1e-12
            )
            checked.add(key)
            continue
        values = np.array(list(map(float, args)))
        count[tag] += 1
        if tag == 'POSE':
            frames = reference[int(key)]
            com = sum((frames[name] @ center)[:3] * m for name, m, center in masses) / total
            errors['com_m'] = max(errors['com_m'], np.linalg.norm(com - values))
        elif tag == 'SPHERE':
            frame, pt, radius = contacts[key]
            err = np.linalg.norm((frames[frame] @ pt)[:3] - values[:3])
            errors['feet_m'] = max(errors['feet_m'], err, abs(radius - values[3]))
        else:
            assert tag in ['BODY', 'SITE']
            key = 'imu_link' if key == 'imu' else key
            expected = frames[key]
            err = np.linalg.norm(values[:3] - expected[:3, 3])
            delta = values[3:].reshape(3, 3) @ expected[:3, :3].T
            errors['position_m'] = max(errors['position_m'], err)
            errors['angle_rad'] = max(
                errors['angle_rad'], Rotation.from_matrix(delta).magnitude()
            )
    assert checked == set(names) and count['POSE'] == len(cases)
    assert count['BODY'] == len(cases) * (30 if robot == 'g1' else 17)
    assert count['SITE'] == len(cases) * (2 if robot == 'g1' else 1)
    assert count['SPHERE'] == len(cases) * len(contacts)
    assert abs(total - mass) < 1e-10 and max(errors.values()) < 1e-10, errors


def test_simulation_launch(plan, package):
    sim = plan(package, 'bringup_sim')
    hw = plan(package, 'bringup_rl')
    assert not any('joy' in name or 'unitree' in name for name, _ in sim)
    model, *layers = dict(sim)['ros2_control_node']
    real, *real_layers = dict(hw)['ros2_control_node']
    assert layers == real_layers
    assert [p for n, p in sim if n == 'spawner'] == [p for n, p in hw if n == 'spawner']
    xml = ET.fromstring(model['robot_description'])
    assert xml.findtext('ros2_control/hardware/plugin') == 'legged_sim_hardware/SimSystemInterface'
    assert xml.findtext(".//param[@name='enable_lowlevel_write']").lower() == 'true'
    assert ET.fromstring(real['robot_description']).findtext(
        'ros2_control/hardware/plugin').startswith('legged_unitree_hardware/')

    g1 = package == 'g1_description'
    assert ('goal_manager_node' in dict(sim)) == g1
    assert ('goal_manager_node' in dict(hw)) == g1
    params, = dict(sim)['legged_mujoco_sim']
    config = yaml.safe_load(Path(params['config_file']).read_text())
    expected = ('package://g1_description/mjcf/scenes/arena_training.xml' if g1 else
                'package://legged_mujoco_sim/scenes/arena_flat.xml')
    assert not params['scene'] and config['sim']['arena_path'] == expected
    assert params['perception'] == ('height_scan' if g1 else 'none')
    assert params['studio_teleop'] and 'studio_teleop' in dict(sim)
    keyboard, options = dict(sim)['studio_teleop']
    assert keyboard['controller_bindings.off'] == '0'
    assert not options['localization_mapping']


@pytest.mark.parametrize('args', [{'headless': 'true'}, {'studio_teleop': 'false'}])
def test_external_control(plan, package, args):
    nodes = dict(plan(package, 'bringup_sim', **args))
    assert 'studio_teleop' not in nodes and not nodes['legged_mujoco_sim'][0]['studio_teleop']
    assert ('goal_manager_node' in nodes) == (package == 'g1_description')


def test_scene_resolution(plan):
    for package, name, owner in [
        ('go2_description', 'flat', 'legged_mujoco_sim'),
        ('g1_description', 'lio', 'legged_mujoco_sim'),
        ('g1_description', 'slope', 'g1_description'),
    ]:
        nodes = dict(plan(package, 'bringup_sim', scene=name))
        path = Path(nodes['legged_mujoco_sim'][0]['scene'])
        assert path.is_relative_to(share(owner)) and path.name == f'arena_{name}.xml'
    plan('go2_description', 'bringup_sim', scene='training', reject=True)
    uri = 'package://g1_description/mjcf/scenes/arena_training.xml'
    nodes = dict(plan('go2_description', 'bringup_sim', scene=uri))
    assert nodes['legged_mujoco_sim'][0]['scene'] == uri


def terrain_heights(probe, name, points):
    arena = share('g1_description') / f'mjcf/scenes/arena_{name}.xml'
    result = subprocess.run(
        [probe, arena, '--heights'], input=''.join(f'{x} {y}\n' for x, y in points),
        text=True, capture_output=True, check=True)
    heights = np.fromstring(result.stdout, sep=' ')
    assert len(heights) == len(points)
    return heights


@pytest.mark.parametrize('kind, side', [('stepping_stones', 1), ('pallets', -1)])
@pytest.mark.parametrize('layout, lane', [('horizontal', 5.5), ('random_height', 8), ('up_down', 3)])
def test_gaps_remain_open(probe, kind, side, layout, lane):
    # Compare physical support in both arrangements, regardless of XML includes.
    name = f'{kind}_{layout}'
    start, gap = terrain_heights(probe, name, [(0, 0), (0.9, 0)])
    assert abs(start) < 1e-6 and gap < -0.3
    y = side * lane
    assert terrain_heights(probe, 'training', [(-2.5, y), (-3.4, y)]) == pytest.approx([start, gap])
    if layout == 'up_down':
        middle, end = terrain_heights(probe, name, [(4, 0), (8, 0)])
        assert middle > start and end == pytest.approx(start, abs=1e-6)


@pytest.mark.parametrize('name', ['slope', 'stairs_up_down'])
def test_paired_corridors(probe, name):
    heights = terrain_heights(probe, name, [(x, 0) for x in np.linspace(0, 10, 501)])
    assert heights.min() >= -1e-6
    assert heights[[0, -1]] == pytest.approx([0, 0], abs=1e-6)
    assert heights.max() > 0 and heights[len(heights) // 2] == pytest.approx(heights.max())


def test_g1_combined_arena(probe):
    aisle = [(x, y) for y in np.linspace(-9, 9, 181) for x in (-1.95, 0, 1.95)]
    assert np.allclose(terrain_heights(probe, 'training', aisle), 0, atol=1e-6)
    center = terrain_heights(probe, 'training', [(x, 0) for x in np.linspace(-11, 14, 251)])
    assert center.min() >= -1e-6
    for name, lane in [('rough', -3.5), ('platforms', -7.5)]:
        xs = np.linspace(0, 3, 100)
        heights = terrain_heights(probe, name, [(x, 0) for x in xs])
        assert np.ptp(heights) > 0
        assert np.ptp(terrain_heights(probe, 'training', [(x + 3, lane) for x in xs])) > 0


def test_simulation_scene_and_profiles(plan, package, tmp_path):
    sim = dict(plan(package, 'bringup_sim', scene='stairs', perception='height_scan'))
    params, = sim['legged_mujoco_sim']
    assert Path(params['scene']) == share('legged_mujoco_sim') / 'scenes/arena_stairs.xml'
    assert params['perception'] == 'height_scan'
    assert Path(params['lidar_extrinsics_file']) == (
        share(package) / 'config/calibration/lidar_extrinsics.yaml')
    custom = tmp_path / 'custom.xml'
    plan(package, 'bringup_sim', scene=str(custom), reject=True)
    custom.write_text('<mujoco/>')
    sim = dict(plan(package, 'bringup_sim', scene=str(custom), perception='both'))
    assert sim['legged_mujoco_sim'][0]['scene'] == str(custom)
    plan(package, 'bringup_sim', mapping='true', perception='height_scan', reject=True)
    profile = yaml.safe_load((share(package) / 'config/sensors/sim.yaml').read_text())
    assert profile['lidar']['point_time_unit'] == 'ns'
    assert profile['lidar']['cloud_format'] == 'pointcloud2_xyzir_time'


def test_sim_height_visualization(plan, package, tmp_path):
    args = dict(perception='height_scan')
    sim = dict(plan(package, 'bringup_sim', **args))
    assert not sim['legged_mujoco_sim'][0]['show_height_scan']
    assert 'rviz2' not in sim
    sim = dict(plan(package, 'bringup_sim', **args, headless='false',
                    show_height_scan='true', use_rviz='true'))
    assert sim['legged_mujoco_sim'][0]['show_height_scan']
    assert 'rviz2' not in sim
    assert 'elevation_height_scan_node' not in sim

    config = yaml.safe_load((share(package) / 'config/sim/mujoco.yaml').read_text())
    config['studio']['show_height_scan'] = True
    file = tmp_path / 'mujoco.yaml'
    file.write_text(yaml.safe_dump(config))
    args.update(config_file=str(file), headless='false')
    sim = dict(plan(package, 'bringup_sim', **args))
    assert sim['legged_mujoco_sim'][0]['show_height_scan']
    sim = dict(plan(package, 'bringup_sim', **args, show_height_scan='false'))
    assert not sim['legged_mujoco_sim'][0]['show_height_scan']


def test_policy_bundles(package):
    root = share(package)
    registry = yaml.safe_load((root / 'config/ros2_control/rl.yaml').read_text())
    for name in registry['controller_manager']['ros__parameters']:
        params = registry[name]['ros__parameters']
        uri = params['policy_config_path']
        prefix = f'package://{package}/'
        assert uri.startswith(prefix)
        file = root / uri.removeprefix(prefix)
        model = yaml.safe_load(file.read_text())['model']
        assert (file.parent / model['path']).is_file()
        assert params['update_rate'] * model['dt'] == pytest.approx(1)


def test_sim_mapping_profile(plan, tmp_path, monkeypatch):
    from unittest.mock import Mock
    # Inspect the unified launch without starting a ROS adapter, CUDA or a driver.
    monkeypatch.setattr('launch_ros.ros_adapters.get_ros_node', Mock())
    (tmp_path / 'lib/python3.10/site-packages/elevation_mapping_cupy').mkdir(parents=True)
    actions = plan('g1_description', 'bringup_sim', scene='lio', perception='both',
                   mapping='true', use_rviz='true', venv_path=str(tmp_path))
    assert sum(name == 'rviz2' for name, _ in actions) == 1
    nodes = dict(actions)
    assert nodes['rviz2'] == [share('g1_description') / 'rviz2/elevation.rviz']
    assert 'elevation_height_scan_node' in nodes
    assert 'livox_ros_driver2_node' not in nodes
    assert 'imu_propagator_node' in nodes
    params = nodes['fastlio_mapping'][1]
    assert params['common.lid_topic'] == '/sim/lidar/points'
    assert params['common.imu_topic'] == '/sim/lidar/imu'
    assert params['preprocess.lidar_type'] == 2
    assert params['preprocess.timestamp_unit'] == 3
    file = share('g1_description') / 'config/calibration/lidar_extrinsics.yaml'
    extrinsics = yaml.safe_load(file.read_text())['lidar_imu_to_cloud']
    assert np.allclose(params['mapping.extrinsic_T'], extrinsics['xyz'])
    assert np.allclose(params['mapping.extrinsic_R'],
                       Rotation.from_euler('xyz', extrinsics['rpy']).as_matrix().ravel())
