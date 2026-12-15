import math
import xml.etree.ElementTree as ET

from launch_ros.actions import Node


def configure(root, context):
    if root.find("link[@name='controlbox']") is None:
        raise ValueError('Velodyne simulation requires the MoMa controlbox link')
    if root.find("link[@name='velodyne']") is not None:
        raise ValueError('The robot already has a velodyne link')
    mount = []
    for name, default in (('velodyne_xyz', '0.4 0 0.4'), ('velodyne_rpy', '0 0 0')):
        value = context.launch_configurations.get(name, default)
        try:
            numbers = [float(part) for part in value.split()]
        except ValueError as error:
            raise ValueError(f'{name} must contain three finite numbers') from error
        if len(numbers) != 3 or not all(math.isfinite(number) for number in numbers):
            raise ValueError(f'{name} must contain three finite numbers')
        mount.append(value)
    xyz, rpy = mount

    link = ET.SubElement(root, 'link', {'name': 'velodyne'})
    for name, height, center, color in (
            ('base', '0.012', '-0.066', '0.65 0.67 0.69 1'),
            ('window', '0.046', '-0.037', '0.08 0.09 0.10 1'),
            ('top', '0.014', '-0.007', '0.65 0.67 0.69 1')):
        visual = ET.SubElement(link, 'visual', {'name': f'velodyne_{name}'})
        ET.SubElement(visual, 'origin', {'xyz': f'0 0 {center}'})
        ET.SubElement(ET.SubElement(visual, 'geometry'), 'cylinder', {'radius': '0.0515', 'length': height})
        material = ET.SubElement(visual, 'material', {'name': f'velodyne_{name}_material'})
        ET.SubElement(material, 'color', {'rgba': color})
    joint = ET.SubElement(root, 'joint', {'name': 'controlbox_to_velodyne', 'type': 'fixed'})
    ET.SubElement(joint, 'parent', {'link': 'controlbox'})
    ET.SubElement(joint, 'child', {'link': 'velodyne'})
    ET.SubElement(joint, 'origin', {'xyz': xyz, 'rpy': rpy})

    gazebo = ET.SubElement(root, 'gazebo', {'reference': 'controlbox'})
    sensor = ET.SubElement(gazebo, 'sensor', {'name': 'sim_velodyne', 'type': 'gpu_lidar'})
    ET.SubElement(sensor, 'pose').text = f'{xyz} {rpy}'
    ET.SubElement(sensor, 'topic').text = '/sim_lidar/velodyne'
    ET.SubElement(sensor, 'gz_frame_id').text = 'velodyne'
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = '10'
    lidar = ET.SubElement(sensor, 'lidar')
    scan = ET.SubElement(lidar, 'scan')
    for axis, values in (
            ('horizontal', (1800, 1, -math.pi, math.pi)),
            ('vertical', (16, 1, -math.pi / 12, math.pi / 12))):
        element = ET.SubElement(scan, axis)
        for name, value in zip(('samples', 'resolution', 'min_angle', 'max_angle'), values):
            ET.SubElement(element, name).text = str(value)
    scan_range = ET.SubElement(lidar, 'range')
    for name, value in (('min', 0.3), ('max', 100.0), ('resolution', 0.01)):
        ET.SubElement(scan_range, name).text = str(value)
    return [Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=[
        '/sim_lidar/velodyne/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
    ], remappings=[('/sim_lidar/velodyne/points', '/velodyne_points')],
        parameters=[{'override_frame_id': 'velodyne'}], output='screen')]