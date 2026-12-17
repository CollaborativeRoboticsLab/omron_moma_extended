import importlib.util
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch.conditions import evaluate_condition_expression
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def configure(root, context):
    for visual in root.findall('.//visual'):
        mesh = visual.find('geometry/mesh')
        material = visual.find('material')
        if (mesh is not None and material is not None and
                mesh.get('filename', '').startswith('package://tm_description/') and
                mesh.get('filename', '').lower().endswith('.obj') and
                material.get('name') == 'moma_tm_none'):
            visual.remove(material)
    nodes = []
    gripper = LaunchConfiguration('gripper').perform(context)
    family = LaunchConfiguration('gripper_family').perform(context)
    enabled = evaluate_condition_expression(context, [LaunchConfiguration('gripper_camera')])
    if family == 'onrobot' and gripper != 'none' and enabled:
        mount_path = os.path.join(os.path.dirname(__file__), 'wrist_camera_mount.urdf.xacro')
        mount = ET.fromstring(xacro.process_file(mount_path).toxml())
        root.extend(mount)
        ET.SubElement(root, 'link', {'name': 'onrobot_camera_adapter'})
        joint = ET.SubElement(root, 'joint', {'name': 'onrobot_camera_adapter_joint', 'type': 'fixed'})
        ET.SubElement(joint, 'parent', {'link': 'camera_mount_link'})
        ET.SubElement(joint, 'child', {'link': 'onrobot_camera_adapter'})
        ET.SubElement(joint, 'origin', {'xyz': '0 0 0.008'})
        root.find("joint[@name='onrobot_mount_joint']/parent").set('link', 'onrobot_camera_adapter')
        path = os.path.join(get_package_share_directory('omron_moma_custom'), 'launch', 'simulation.launch.py')
        spec = importlib.util.spec_from_file_location('custom_wrist_camera', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        module.add_wrist_camera(root)
        nodes.append(Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=[
            '/wrist_camera/color/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/wrist_camera/color/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/wrist_camera/depth/image_rect_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/wrist_camera/depth/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ], output='screen'))
        nodes.append(Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=[
            '/wrist_camera/depth/image_rect_raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        ], remappings=[('/wrist_camera/depth/image_rect_raw/points', '/wrist_camera/depth/points')],
            parameters=[{'override_frame_id': 'camera_depth_frame'}], output='screen'))
    for package, filename in (
            ('omron_moma_velodyne', 'velodyne.py'),
            ('omron_moma_femtobolt', 'femtobolt.py')):
        path = os.path.join(get_package_share_directory(package), 'launch', filename)
        spec = importlib.util.spec_from_file_location(f'{package}_simulation_extension', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        nodes.extend(module.configure(root, context))
    return nodes