import math
import xml.etree.ElementTree as ET

from launch_ros.actions import Node


def configure(root, context):
    if root.find("link[@name='controlbox']") is None:
        raise ValueError('Femto Bolt simulation requires the MoMa controlbox link')
    if root.find("link[@name='femtobolt_link']") is not None:
        raise ValueError('The robot already has a femtobolt_link')
    mount = []
    for name, default in (('femtobolt_xyz', '0.4 0 0.4'), ('femtobolt_rpy', '0 0 0')):
        value = context.launch_configurations.get(name, default)
        try:
            numbers = [float(part) for part in value.split()]
        except ValueError as error:
            raise ValueError(f'{name} must contain three finite numbers') from error
        if len(numbers) != 3 or not all(math.isfinite(number) for number in numbers):
            raise ValueError(f'{name} must contain three finite numbers')
        mount.append(value)
    xyz, rpy = mount

    link = ET.SubElement(root, 'link', {'name': 'femtobolt_link'})
    visual = ET.SubElement(link, 'visual')
    ET.SubElement(ET.SubElement(visual, 'geometry'), 'box', {'size': '0.025 0.095 0.025'})
    material = ET.SubElement(visual, 'material', {'name': 'femtobolt_material'})
    ET.SubElement(material, 'color', {'rgba': '0.12 0.13 0.14 1'})
    joint = ET.SubElement(root, 'joint', {'name': 'controlbox_to_femtobolt', 'type': 'fixed'})
    ET.SubElement(joint, 'parent', {'link': 'controlbox'})
    ET.SubElement(joint, 'child', {'link': 'femtobolt_link'})
    ET.SubElement(joint, 'origin', {'xyz': xyz, 'rpy': rpy})

    gazebo = ET.SubElement(root, 'gazebo', {'reference': 'controlbox'})
    bridges = []
    for stream, sensor_type, width, height, fov in (
            ('color', 'camera', '1280', '720', '1.57'),
            ('depth', 'depth_camera', '640', '576', '1.33')):
        parent_frame = 'femtobolt_link'
        if stream == 'depth':
            parent_frame = 'femtobolt_depth_frame'
            ET.SubElement(root, 'link', {'name': parent_frame})
            joint = ET.SubElement(root, 'joint', {'name': 'femtobolt_depth_joint', 'type': 'fixed'})
            ET.SubElement(joint, 'parent', {'link': 'femtobolt_link'})
            ET.SubElement(joint, 'child', {'link': parent_frame})
        frame = f'femtobolt_{stream}_optical_frame'
        ET.SubElement(root, 'link', {'name': frame})
        joint = ET.SubElement(root, 'joint', {'name': f'femtobolt_{stream}_optical_joint', 'type': 'fixed'})
        ET.SubElement(joint, 'parent', {'link': parent_frame})
        ET.SubElement(joint, 'child', {'link': frame})
        ET.SubElement(joint, 'origin', {'rpy': f'{-math.pi / 2} 0 {-math.pi / 2}'})
        topic = f'/femtobolt/{stream}/image_raw'
        info_topic = f'/femtobolt/{stream}/camera_info'
        sensor = ET.SubElement(gazebo, 'sensor', {'name': f'sim_femtobolt_{stream}', 'type': sensor_type})
        ET.SubElement(sensor, 'pose').text = f'{xyz} {rpy}'
        ET.SubElement(sensor, 'topic').text = topic
        ET.SubElement(sensor, 'gz_frame_id').text = frame
        ET.SubElement(sensor, 'always_on').text = 'true'
        ET.SubElement(sensor, 'update_rate').text = '30'
        camera = ET.SubElement(sensor, 'camera')
        ET.SubElement(camera, 'camera_info_topic').text = info_topic
        ET.SubElement(camera, 'horizontal_fov').text = fov
        image = ET.SubElement(camera, 'image')
        for name, value in (('width', width), ('height', height), ('format', 'R8G8B8')):
            ET.SubElement(image, name).text = value
        clip = ET.SubElement(camera, 'clip')
        ET.SubElement(clip, 'near').text = '0.25'
        ET.SubElement(clip, 'far').text = '5.0'
        bridges.extend([f'{topic}@sensor_msgs/msg/Image[gz.msgs.Image',
                        f'{info_topic}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'])
    return [
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridges, output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=[
            '/femtobolt/depth/image_raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        ], remappings=[('/femtobolt/depth/image_raw/points', '/femtobolt/depth/points')],
            parameters=[{'override_frame_id': 'femtobolt_depth_frame'}], output='screen'),
    ]