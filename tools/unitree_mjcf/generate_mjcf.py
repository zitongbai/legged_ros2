#!/usr/bin/env python3
"""Rebuild Unitree G1 Rev 1.0 or Go2 MJCF from local Xacro and policy defaults."""

import argparse
import hashlib
import subprocess
import xacro
from pathlib import Path
from collections import defaultdict
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

ROOT = Path(__file__).resolve().parents[2]
UPSTREAM = {
    'g1': (
        'unitree_ros/42af0795621533717003885bdcbe1c88266a1ce4/'
        'robots/g1_description/g1_29dof_rev_1_0.xml',
        '165fa7a5275745e45fa25e1bc78010c1055d81bb81c013b3c7bc8b9347a3b9c3',
    ),
    'go2': (
        'unitree_mujoco/1a37b051a10be723405b7ed6dc839361af036d88/unitree_robots/go2/go2.xml',
        '2014a3d76e30f17ab9447d8a67bd015291f74fa4d71ae30d005f1a32bd693d4b',
    ),
}


def vector(s):
    return np.fromstring(s, sep=' ')


def fmt(a):
    return ' '.join(f'{v:.16g}' for v in a)


def origin(node):
    t = np.eye(4)
    o = node.find('origin')
    if o is not None:
        t[:3, 3] = vector(o.get('xyz', '0 0 0'))
        t[:3, :3] = Rotation.from_euler('xyz', vector(o.get('rpy', '0 0 0'))).as_matrix()
    return t


def pose(t):
    q = Rotation.from_matrix(t[:3, :3]).as_quat()
    return dict(pos=fmt(t[:3, 3]), quat=fmt(np.roll(q, 1)))


def fuse(parts):
    # Fixed links in URDF share an MJCF body. Translate inertias about the combined COM.
    mass = sum(p[0] for p in parts)
    com = sum(m * t[:3, 3] for m, t, _ in parts) / mass
    inertia = np.zeros((3, 3))
    for m, t, i in parts:
        d = t[:3, 3] - com
        r = t[:3, :3]
        inertia += r @ i @ r.T + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    values, axes = np.linalg.eigh(inertia)
    assert min(values) > 0 and values[2] <= values[0] + values[1] + 1e-12
    axes[:, 2] *= np.linalg.det(axes)
    q = Rotation.from_matrix(axes).as_quat()
    return dict(
        mass=f'{mass:.16g}', pos=fmt(com), quat=fmt(np.roll(q, 1)), diaginertia=fmt(values)
    )


def convert(robot, source):
    package = ROOT / 'robots' / (robot + '_description')
    folder = package / 'mjcf'
    url, checksum = UPSTREAM[robot]
    if source:
        xml = source.read_bytes()
    else:
        xml = subprocess.check_output(
            [
                'curl',
                '-fsSL',
                '--retry',
                '3',
                'https://raw.githubusercontent.com/unitreerobotics/' + url,
            ]
        )
    if hashlib.sha256(xml).hexdigest() != checksum:
        raise ValueError('Unexpected upstream MJCF checksum')
    m = ET.fromstring(xml)
    launch = yaml.safe_load((package / 'config/launch.yaml').read_text())
    filename = launch['description_file']
    u = ET.fromstring(xacro.process_file(str(package / 'urdf' / filename)).toxml())
    g1 = robot == 'g1'
    root = 'pelvis' if g1 else 'base'
    m.set('model', robot + '_urdf_aligned')
    # Separate the world and robot so additional scenes need no URDF changes.
    if g1:
        for section in [
            m.find('visual'),
            m.find('statistic'),
            m.findall('worldbody')[1],
            m.findall('asset')[1],
        ]:
            m.remove(section)
        for imu in ['pelvis', 'torso']:
            ET.SubElement(
                m.find('sensor'),
                'framequat',
                name='imu-' + imu + '-orientation',
                objtype='site',
                objname='imu_in_' + imu,
            )
    else:
        m.find('worldbody/body').set('name', root)
        # Xacro explicitly specifies zero damping and friction on all Go2 hinges.
        default_joint = m.find('./default/default/joint')
        for attr in ['damping', 'frictionloss']:
            default_joint.attrib.pop(attr)
        m.find('keyframe/key').set('ctrl', fmt(np.zeros(12)))
        for node in m.find('default').iter('motor'):
            node.attrib.pop('ctrlrange', None)
        for node in m.find('default').iter('joint'):
            node.attrib.pop('range', None)
        m.find('.//default[@class="foot"]/geom').attrib.pop('pos')
        m.find('.//default[@class="foot"]/geom').attrib.pop('size')
    bodies = {b.get('name'): b for b in m.iter('body')}
    motors = {a.get('joint'): a for a in m.find('actuator')}
    joints = {j.find('child').get('link'): j for j in u.findall('joint')}
    assert set(motors) == {j.get('name') for j in joints.values() if j.get('type') == 'revolute'}
    for body in bodies.values():
        for geom in body.findall('geom'):
            if geom.get('contype') != '0' and geom.get('class') != 'visual':
                body.remove(geom)
    meshes = {a.get('file'): a.get('name') for a in m.findall('asset/mesh')}

    def owner(link):
        if link == root or joints[link].get('type') == 'revolute':
            return link, np.eye(4)
        j = joints[link]
        assert j.get('type') == 'fixed'
        parent, t = owner(j.find('parent').get('link'))
        return parent, t @ origin(j)

    parts = defaultdict(list)
    for link in u.findall('link'):
        name = link.get('name')
        body_name, t = owner(name)
        body = bodies[body_name]
        if name != root and joints[name].get('type') == 'revolute':
            j = joints[name]
            parent, offset = owner(j.find('parent').get('link'))
            assert body in bodies[parent].findall('body')
            body.attrib.update(pose(offset @ origin(j)))
            hinge = body.find('joint')
            assert hinge.get('name') == j.get('name')
            if g1:
                # Unitree's simulation model supplies reflected motor inertia omitted by Rev 1.0.
                hinge.set('armature', '0.01')
            else:
                dyn = j.find('dynamics')
                hinge.attrib.update(damping=dyn.get('damping'), frictionloss=dyn.get('friction'))
            limit = j.find('limit')
            effort = float(limit.get('effort'))
            bounds = fmt([-effort, effort])
            hinge.attrib.update(
                axis=j.find('axis').get('xyz'),
                range=limit.get('lower') + ' ' + limit.get('upper'),
                actuatorfrcrange=bounds,
            )
            motors[j.get('name')].attrib.update(name=j.get('name'), ctrlrange=bounds)
        if name in ['imu_in_torso', 'imu_in_pelvis', 'imu_link']:
            site = body.find('site')
            site.attrib.update(pose(t))
        if name.endswith('_foot'):
            assert bodies[name] in body.findall('body')
            bodies[name].attrib.update(pose(t))
        inertial = link.find('inertial')
        if inertial is not None:
            i = inertial.find('inertia')
            tensor = np.array(
                [[float(i.get('i' + ''.join(sorted((a, b))))) for b in 'xyz'] for a in 'xyz']
            )
            parts[body_name].append(
                (float(inertial.find('mass').get('value')), t @ origin(inertial), tensor)
            )
        for idx, coll in enumerate(link.findall('collision')):
            shape = coll.find('geometry')[0]
            kw = pose(t @ origin(coll))
            kw.update(
                type=shape.tag, name=f'{name}_collision_{idx}', group='3', rgba='0.45 0.55 0.65 0'
            )
            if not g1:
                kw['class'] = 'foot' if name.endswith('_foot') else 'collision'
            if shape.tag == 'mesh':
                kw['mesh'] = meshes[Path(shape.get('filename')).name]
            elif shape.tag == 'sphere':
                kw['size'] = shape.get('radius')
                kw['name'] = f'{name}_contact_{idx}'
            elif shape.tag == 'cylinder':
                kw['size'] = fmt([float(shape.get('radius')), float(shape.get('length')) / 2])
            elif shape.tag == 'box':
                kw['size'] = fmt(vector(shape.get('size')) / 2)
            else:
                raise ValueError(shape.tag)
            ET.SubElement(body, 'geom', kw)
    for name, items in parts.items():
        bodies[name].find('inertial').attrib = fuse(items)
    params = yaml.safe_load((package / 'config/ros2_control/rl.yaml').read_text())
    uri = params[launch['default_rl_controller']]['ros__parameters']['policy_config_path']
    policy = yaml.safe_load(
        (package / uri.removeprefix(f'package://{robot}_description/')).read_text()
    )['robot']
    q = dict(zip(policy['joint_names'], policy['default_joint_pos'], strict=True))
    assert set(q) == set(motors)
    order = [j.get('name') for j in m.find('worldbody').iter('joint') if j.get('type') != 'free']
    if g1:
        ET.SubElement(m, 'keyframe')
    z = 0.80 if g1 else 0.34
    ET.SubElement(
        m.find('keyframe'),
        'key',
        name='policy_pose',
        qpos=fmt([0, 0, z, 1, 0, 0, 0] + [q[n] for n in order]),
    )
    ET.indent(m)
    (folder / 'robot.xml').write_text(ET.tostring(m, encoding='unicode') + chr(10))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('robot', choices=UPSTREAM)
    parser.add_argument('--source', type=Path, help='Use a local copy of the pinned upstream XML')
    args = parser.parse_args()
    convert(args.robot, args.source)
