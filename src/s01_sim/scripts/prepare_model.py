#!/usr/bin/env python3
"""Build a simulation-only CAD snapshot; never edit hardware description files."""
import copy
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import trimesh

def _resolve_paths():
    script_dir = Path(__file__).resolve().parent
    candidate_pkg = script_dir.parent
    if (candidate_pkg / 'urdf/s01.urdf.xacro').is_file():
        return candidate_pkg, candidate_pkg.parent
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('s01_sim'))
        # Search upwards for src directory
        for parent in share.parents:
            if (parent / 'src/haier_robot_urdf').is_dir():
                return share, parent / 'src'
    except Exception:
        pass
    return candidate_pkg, candidate_pkg.parent

PKG, SRC = _resolve_paths()
X = 'http://www.ros.org/wiki/xacro'
ET.register_namespace('xacro', X)


def main():
    source = SRC / 'haier_robot_urdf/urdf/haier_robot_urdf.urdf'
    hardware = SRC / 'robot_bringup/urdf/robot.urdf'
    robot = ET.parse(source).getroot()
    hw = ET.parse(hardware).getroot()
    report = {'source_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
              'hardware_sha256': hashlib.sha256(hardware.read_bytes()).hexdigest(),
              'assumptions': [], 'inertia_errors': [], 'inertia_proxies': [], 'convex_collisions': []}
    # Keep CAD wheel geometry: renaming is an API correction, not a wheel-track calibration.
    rename = {'left_wheel_joint': 'wheel_left_joint', 'right_wheel_joint': 'wheel_right_joint',
              'left_wheel_Link': 'wheel_left_link', 'right_wheel_Link': 'wheel_right_link'}
    for element in robot.iter():
        for key, value in list(element.attrib.items()):
            if key in ('name', 'link', 'reference') and value in rename:
                element.set(key, rename[value])
    links = {x.get('name') for x in robot.findall('link')}
    joints = {x.get('name'): x for x in robot.findall('joint')}
    # Add missing navigation frames from the hardware file, with their original parent chain.
    for joint in hw.findall('joint'):
        child = joint.find('child').get('link')
        if child not in links:
            robot.append(copy.deepcopy(next(x for x in hw.findall('link') if x.get('name') == child)))
            robot.append(copy.deepcopy(joint))
            links.add(child)
    # The lidar is part of the CAD assembly.  Keep its CAD transform; the
    # reduced hardware description only contributes frames that CAD lacks.
    joints['bozi_joint'].find('limit').set('lower', '-0.17453292519943295')
    joints['bozi_joint'].find('limit').set('upper', '0.5235987755982988')
    report['assumptions'] += [
        'Head pitch follows specification -10 to +30 degrees along existing CAD -Y axis.',
        'Both arms retain 7 CAD joints; 6-DoF actuator coupling is not known.',
        'CAD fixed three-finger hands retained; ROHand dynamics are not implemented.',
        'CAD lidar pose is preserved; only sensor frames absent from CAD use nominal hardware poses.',
        'Head IMU remains fixed to base as in hardware TF; moving-head extrinsic needs measurement.']
    # Add optical frames for the CAD RGB cameras. RGB-D frames already use optical axes.
    for parent in ['head_camer_Link', 'right_arm_camer_Link']:
        child = parent + '_optical'
        ET.SubElement(robot, 'link', name=child)
        joint = ET.SubElement(robot, 'joint', name=child + '_joint', type='fixed')
        ET.SubElement(joint, 'parent', link=parent)
        ET.SubElement(joint, 'child', link=child)
        ET.SubElement(joint, 'origin', xyz='0 0 0', rpy='-1.57079632679 0 -1.57079632679')
    for link in robot.findall('link'):
        name = link.get('name')
        inertia = link.find('inertial')
        if inertia is not None:
            m = float(inertia.find('mass').get('value'))
            if m == 0 and name == 'right_arm_base_Link':
                # Fixed mounting bracket: explicitly provisional 1 g / 1 cm cube.
                inertia.find('mass').set('value', '0.001')
                inertia.find('inertia').attrib.update(ixx='1.6666667e-8', iyy='1.6666667e-8',
                                                     izz='1.6666667e-8', ixy='0', ixz='0', iyz='0')
                report['inertia_proxies'].append({'link': name, 'old_mass': 0,
                    'mass_kg': 0.001, 'reason': 'Numerical proxy only; weigh mounting bracket before dynamics acceptance'})
                m = 0.001
            i = inertia.find('inertia').attrib
            a = np.array([[float(i['ixx']), float(i['ixy']), float(i['ixz'])],
                          [float(i['ixy']), float(i['iyy']), float(i['iyz'])],
                          [float(i['ixz']), float(i['iyz']), float(i['izz'])]])
            eigen = np.linalg.eigvalsh(a)
            if m <= 0 or eigen[0] <= 0 or eigen[2] > eigen[0] + eigen[1] + 1e-10:
                report['inertia_errors'].append({'link': name, 'mass': m, 'eigenvalues': eigen.tolist()})
        # Convexify each mesh collision in its original coordinate frame; preserve origin/scale.
        for index, mesh in enumerate(link.findall('collision/geometry/mesh')):
            uri = mesh.get('filename')
            path = SRC / uri.removeprefix('package://')
            geometry = trimesh.load(path, force='mesh', process=False)
            hull = geometry.convex_hull
            target = PKG / 'meshes/collision' / f'{name}_{index}.stl'
            hull.export(target)
            mesh.set('filename', f'package://s01_sim/meshes/collision/{target.name}')
            report['convex_collisions'].append(name)
    report['cad_mass_kg'] = sum(float(m.get('value')) for m in robot.findall('link/inertial/mass'))
    report['moving_joints'] = [j.get('name') for j in robot.findall('joint') if j.get('type') != 'fixed']
    (PKG / 'docs/model_audit.json').write_text(json.dumps(report, indent=2) + '\n')
    if report['inertia_errors']:
        raise ValueError('Invalid CAD inertia: inspect docs/model_audit.json; no invented replacement')

    def classify(elem_name):
        if any(k in elem_name for k in ('left_arm', 'right_arm', 'finger', 'joint8')):
            return 'arms'
        if any(k in elem_name for k in ('scan', 'rgbd', 'depth', 'rear_camera', 'ultrasonic', 'cliff',
                                        'imu_head', 'imu_body', 'head_camer_Link_optical')):
            return 'sensors_frames'
        return 'core'

    groups = {'core': [], 'arms': [], 'sensors_frames': []}
    for element in robot:
        name = element.get('name', '')
        groups[classify(name)].append(element)

    # The two caster collision spheres came from a generic support model rather
    # than S01 CAD.  Retain them only as invisible physics support: rendering
    # them makes them look like incorrectly placed drive wheels.
    for caster_name in ('front_caster_link', 'rear_caster_link'):
        caster_link = next((link for link in robot.findall('link') if link.get('name') == caster_name), None)
        if caster_link is not None:
            visual = caster_link.find('visual')
            if visual is not None:
                caster_link.remove(visual)

    # Core Xacro: chassis, wheels, casters, neck, screen, chassis decorative shells
    core_wrapper = ET.Element('robot')
    core_macro = ET.SubElement(core_wrapper, f'{{{X}}}macro', name='s01_core', params='')
    for el in groups['core']:
        core_macro.append(el)
    # Add surface friction parameters for drive wheels and casters in simulation
    wheel_friction = [
        ('wheel_left_link', 1.0, 1.0, 10000000.0, 1.0),
        ('wheel_right_link', 1.0, 1.0, 10000000.0, 1.0),
    ]
    for link_name, mu1, mu2, kp, kd in wheel_friction:
        gz_el = ET.SubElement(core_macro, 'gazebo', reference=link_name)
        ET.SubElement(gz_el, 'mu1').text = str(mu1)
        ET.SubElement(gz_el, 'mu2').text = str(mu2)
        ET.SubElement(gz_el, 'kp').text = str(kp)
        ET.SubElement(gz_el, 'kd').text = str(kd)
    for caster in ('front_caster_link', 'rear_caster_link'):
        gz_el = ET.SubElement(core_macro, 'gazebo', reference=caster)
        ET.SubElement(gz_el, 'mu1').text = '0.01'
        ET.SubElement(gz_el, 'mu2').text = '0.01'

    ET.indent(core_wrapper)
    ET.ElementTree(core_wrapper).write(PKG / 'urdf/core.xacro', encoding='utf-8', xml_declaration=True)

    # Arms Xacro: dual 7-DoF arms, wrist links, fingers, camera brackets
    arms_wrapper = ET.Element('robot')
    arms_macro = ET.SubElement(arms_wrapper, f'{{{X}}}macro', name='s01_arms', params='')
    for el in groups['arms']:
        arms_macro.append(el)
    ET.indent(arms_wrapper)
    ET.ElementTree(arms_wrapper).write(PKG / 'urdf/arms.xacro', encoding='utf-8', xml_declaration=True)

    # Sensor Frames Xacro: nominal sensor links and frames from hardware TF + optical frames
    sensors_wrapper = ET.Element('robot')
    sensors_macro = ET.SubElement(sensors_wrapper, f'{{{X}}}macro', name='s01_sensors_frames', params='')
    for el in groups['sensors_frames']:
        sensors_macro.append(el)
    ET.indent(sensors_wrapper)
    ET.ElementTree(sensors_wrapper).write(PKG / 'urdf/sensors_frames.xacro', encoding='utf-8', xml_declaration=True)

    # Body Xacro: backwards-compatible composite macro including core, arms, sensors_frames
    body_wrapper = ET.Element('robot')
    ET.SubElement(body_wrapper, f'{{{X}}}include', filename='core.xacro')
    ET.SubElement(body_wrapper, f'{{{X}}}include', filename='arms.xacro')
    ET.SubElement(body_wrapper, f'{{{X}}}include', filename='sensors_frames.xacro')
    body_macro = ET.SubElement(body_wrapper, f'{{{X}}}macro', name='s01_body', params='')
    ET.SubElement(body_macro, f'{{{X}}}s01_core')
    ET.SubElement(body_macro, f'{{{X}}}s01_arms')
    ET.SubElement(body_macro, f'{{{X}}}s01_sensors_frames')
    ET.indent(body_wrapper)
    ET.ElementTree(body_wrapper).write(PKG / 'urdf/body.xacro', encoding='utf-8', xml_declaration=True)

    print(json.dumps({
        'links': len(robot.findall('link')),
        'joints': len(robot.findall('joint')),
        'core_elements': len(groups['core']),
        'arms_elements': len(groups['arms']),
        'sensors_frames_elements': len(groups['sensors_frames']),
        'mass_kg': report['cad_mass_kg'],
        'convex_collisions': len(report['convex_collisions'])
    }))


if __name__ == '__main__':
    main()
