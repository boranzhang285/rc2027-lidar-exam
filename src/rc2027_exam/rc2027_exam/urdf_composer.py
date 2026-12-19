"""Compose a student sensor module with the platform's chassis."""
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np


MOUNTS = {'lidar': 'exam_lidar_mount', 'vision': 'exam_camera_mount'}
PROFILES = {'bare', 'student', 'reference'}
RAYS = {'ray', 'gpu_ray', 'lidar', 'gpu_lidar'}
CAMERAS = {'depth', 'camera', 'multicamera', 'rgbd_camera'}
SENSOR_PLUGINS = {
    'lidar': 'libgazebo_ros_ray_sensor.so',
    'vision': 'libgazebo_ros_camera.so',
}


def _names(root, tag):
    names = [node.get('name') for node in root.iter(tag)]
    if None in names or '' in names or len(names) != len(set(names)):
        raise ValueError(f'Missing or duplicate {tag} name')
    return set(names)


def _check_inertia(link):
    element = link.find('inertial')
    if element is None:
        if link.find('collision') is not None:
            raise ValueError(f'Missing inertia on {link.get("name")}')
        return
    try:
        mass = float(element.find('mass').get('value'))
        inertia = element.find('inertia')
        xx, yy, zz, xy, xz, yz = (float(inertia.get(key)) for key in
                                  ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'))
        matrix = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        if not np.isfinite(mass) or mass <= 0 or not np.isfinite(matrix).all():
            raise ValueError
        a, b, c = np.linalg.eigvalsh(matrix)
        if a <= 0 or c > a + b + 1e-10:
            raise ValueError
    except (ValueError, AttributeError, TypeError, np.linalg.LinAlgError) as exc:
        raise ValueError(f'Invalid physical inertia on {link.get("name")}') from exc


def _link_tree(root):
    links = _names(root, 'link')
    parents = {}
    root_links = {node.get('name') for node in root.findall('link')}
    if links != root_links:
        raise ValueError('Link elements must be direct children of robot')
    for joint in root.findall('joint'):
        parent = joint.find('parent')
        child = joint.find('child')
        parent = None if parent is None else parent.get('link')
        child = None if child is None else child.get('link')
        if parent not in links or child not in links or child in parents:
            raise ValueError(f'Invalid parent/child on {joint.get("name")}')
        parents[child] = parent
    roots = links - parents.keys()
    if len(roots) != 1:
        raise ValueError('URDF must have exactly one link root')
    for link in links:
        chain = set()
        while link in parents:
            if link in chain:
                raise ValueError('Cycle in URDF link tree')
            chain.add(link)
            link = parents[link]
    return links


def compose_urdf(base_path, module_path=None, *, track='lidar', lidar_type='cpu',
                 controllers_path=None):
    if track not in MOUNTS or lidar_type not in {'cpu', 'gpu'}:
        raise ValueError('Invalid exam track or ray backend')
    root = ET.parse(base_path).getroot()
    if root.tag != 'robot':
        raise ValueError('Expected a robot root')
    base_links = _link_tree(root)
    if module_path is not None:
        module = ET.parse(module_path).getroot()
        expected = 'lidar' if track == 'lidar' else 'camera'
        if module.tag != 'exam_sensor_module' or module.get('type') != expected:
            raise ValueError(f'Expected exam_sensor_module type="{expected}"')
        module_links = _names(module, 'link')
        for node in module:
            if node.tag not in {'link', 'joint', 'gazebo'}:
                raise ValueError(f'Unexpected module element {node.tag}')
            if node.tag == 'gazebo' and node.get('reference') not in module_links | {MOUNTS[track]}:
                raise ValueError('Sensor Gazebo reference must belong to the module or its mount')
            if node.tag == 'joint':
                child = node.find('child')
                parent = node.find('parent')
                if (child is None or child.get('link') not in module_links or parent is None
                        or parent.get('link') not in module_links | base_links):
                    raise ValueError('Module joint must attach module links to the chassis')
        allowed = RAYS if track == 'lidar' else CAMERAS
        for sensor in module.iter('sensor'):
            if sensor.get('type') not in allowed:
                raise ValueError(f'Sensor type {sensor.get("type")} prohibited for {track}')
        direct_plugins = {p for sensor in module.iter('sensor') for p in sensor.findall('plugin')}
        for plugin in module.iter('plugin'):
            if plugin not in direct_plugins or plugin.get('filename') != SENSOR_PLUGINS[track]:
                raise ValueError('Only the track sensor plugin may be injected')
        root.extend(module)
    _link_tree(root)
    _names(root, 'sensor')
    plugins = ET.Element('plugins')
    plugins.extend(root.findall('.//gazebo//plugin'))
    _names(plugins, 'plugin')
    joint_names = [node.get('name') for node in root.findall('joint')]
    if None in joint_names or len(joint_names) != len(set(joint_names)):
        raise ValueError('Missing or duplicate joint name')
    for link in root.findall('link'):
        _check_inertia(link)
    for sensor in root.iter('sensor'):
        if sensor.get('type') in {'ray', 'gpu_ray'}:
            sensor.set('type', 'gpu_ray' if lidar_type == 'gpu' else 'ray')
    if controllers_path is not None:
        root.find("gazebo/plugin[@name='exam_control']/parameters").text = str(controllers_path)
    return ET.tostring(ET.fromstring(ET.tostring(root)), encoding='unicode')


def profile_module(track, profile, dimension, platform_share, reference_share=None):
    if profile not in PROFILES or track not in MOUNTS or dimension not in {'2d', '3d'}:
        raise ValueError('Invalid exam sensor profile')
    if profile == 'bare':
        return None
    if profile == 'student':
        filename = 'lidar_module.urdf.xml' if track == 'lidar' else 'camera_module.urdf.xml'
        return Path(platform_share) / 'urdf/modules' / filename
    if reference_share is None:
        from ament_index_python.packages import get_package_share_directory
        reference_share = get_package_share_directory('rc2027_exam_ref')
    filename = f'lidar_{dimension}_ref.urdf.xml' if track == 'lidar' else 'camera_depth_ref.urdf.xml'
    return Path(reference_share) / 'urdf' / filename
