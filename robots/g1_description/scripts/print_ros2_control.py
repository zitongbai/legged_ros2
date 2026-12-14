import argparse
from pathlib import Path
import xml.etree.ElementTree as ET


def load_model(path):
    path = Path(path)
    if path.suffix == '.xacro':
        import xacro
        return ET.fromstring(xacro.process_file(str(path)).toxml())
    return ET.parse(path).getroot()


def print_joint_names(urdf_path):
    root = load_model(urdf_path)
    joints = root.findall('joint')
    print("Joint names in URDF:")
    for joint in joints:
        name = joint.attrib.get('name')
        if name:
            print(name)


def print_ros2_control_config(urdf_path):
    root = load_model(urdf_path)
    joints = root.findall('joint')

    print("All revolute joints in URDF:")
    for joint in joints:
        name = joint.attrib.get('name')
        if not name:
            print("Joint without name found")
            continue

        type_name = joint.attrib.get('type', 'unknown')
        if type_name != "revolute":
            continue

        print("-", name)

    print("-"*80)
    print("ROS2 control config for revolute joints:")

    joint_cnt = 0
    for joint in joints:
        name = joint.attrib.get('name')
        if not name:
            print("Joint without name found")
            break

        type_name = joint.attrib.get('type', 'unknown')
        if type_name != "revolute":
            continue

        joint_cnt += 1

        limit = joint.find('limit')
        if limit is not None:
            lower = limit.attrib.get('lower', '')
            upper = limit.attrib.get('upper', '')
            effort = limit.attrib.get('effort', '')
            velocity = limit.attrib.get('velocity', '')
        else:
            print(f"Joint {name} does not have limits defined.")
            break

        joint_elem = ET.Element('joint', attrib={'name': '${prefix}'+name})

        for field, lo, hi in (
            ('position', lower, upper),
            ('velocity', str(-float(velocity)), velocity),
            ('effort', str(-float(effort)), effort),
        ):
            cmd = ET.SubElement(joint_elem, 'command_interface', name=field)
            ET.SubElement(cmd, 'param', name='min').text = lo
            ET.SubElement(cmd, 'param', name='max').text = hi
        for field in ('kp', 'kd'):
            ET.SubElement(joint_elem, 'command_interface', name=field)
        for field in ('position', 'velocity', 'effort', 'position_des', 'velocity_des'):
            state = ET.SubElement(joint_elem, 'state_interface', name=field)
            if field == 'position':
                ET.SubElement(state, 'param', name='initial_value').text = '0.0'
        print(ET.tostring(joint_elem, encoding='unicode'))
    print(joint_cnt)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Print ros2_control info from Xacro or URDF.')
    model = Path(__file__).resolve().parents[1] / 'urdf/g1_29dof_rev_1_0.urdf.xacro'
    parser.add_argument('urdf_file', nargs='?', type=Path, default=model)
    print_ros2_control_config(parser.parse_args().urdf_file)
