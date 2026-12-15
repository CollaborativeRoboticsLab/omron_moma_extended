import copy
import importlib.util
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition, evaluate_condition_expression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def create_simulation(context):
    world = LaunchConfiguration('world').perform(context)
    gazebo_worlds = {'empty': 'empty', 'grasp_test': 'grasp_test', 'warehouse': 'industrial-warehouse'}
    if world not in gazebo_worlds:
        raise ValueError(f'Unsupported world: {world}')
    amr_share = get_package_share_directory('omron_amr_simulation')
    description_path = os.path.join(get_package_share_directory('moma_description'), 'xacro', 'ld250_tm12x.urdf.xacro')
    root = ET.fromstring(xacro.process_file(description_path).toxml())
    for gazebo in root.findall('gazebo'):
        for plugin in gazebo.findall('plugin'):
            if plugin.get('filename') in ('libgazebo_ros_control.so', 'libgz_ros2_control-system.so'):
                gazebo.remove(plugin)
    ET.SubElement(ET.SubElement(root, 'gazebo'), 'static').text = 'true'
    lidar = evaluate_condition_expression(context, [LaunchConfiguration('lidar')])
    lidar_nodes = []
    if lidar:
        base_drive = load_module('base_drive', os.path.join(amr_share, 'launch', 'base_drive.py'))
        base_drive.add_lidars(root, prefixed_frames=True)
        lidar_nodes = base_drive.lidar_nodes()
    extension = load_module('velodyne', os.path.join(
        get_package_share_directory('omron_moma_velodyne'), 'launch', 'velodyne.py'))
    sensor_nodes = extension.configure(root, context)
    description = ET.tostring(root, encoding='unicode')
    gazebo_root = copy.deepcopy(root)
    for visual in gazebo_root.findall('.//visual'):
        mesh = visual.find('geometry/mesh')
        material = visual.find('material')
        if mesh is not None and mesh.get('filename', '').lower().endswith('.obj') and material is not None:
            visual.remove(material)
    resources = set()
    for mesh in root.findall('.//mesh'):
        filename = mesh.get('filename', '')
        if filename.startswith('package://'):
            resources.add(filename[len('package://'):].split('/', 1)[0])
    resource_paths = [os.path.dirname(get_package_share_directory(name)) for name in sorted(resources)]
    resource_paths.append(context.environment.get('GZ_SIM_RESOURCE_PATH', ''))
    return [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join(resource_paths)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(amr_share, 'launch', 'simulation.launch.py')),
            launch_arguments={'world_only': 'true', 'world': LaunchConfiguration('world'),
                              'gui': LaunchConfiguration('gui'), 'lidar': LaunchConfiguration('lidar'),
                              'render_sensors': 'true'}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': True}], output='screen'),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             parameters=[{'use_sim_time': True}], output='screen'),
           Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
               arguments=['-d', os.path.join(get_package_share_directory('omron_moma_velodyne'),
                                      'config', 'velodyne.rviz')],
               parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-world', gazebo_worlds[world], '-name', 'ld250_tm12x',
                        '-string', ET.tostring(gazebo_root, encoding='unicode'),
                        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                        '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')], output='screen'),
        *lidar_nodes, *sensor_nodes,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='empty', choices=['empty', 'grasp_test', 'warehouse']),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('lidar', default_value='false', description='Enable standard LD250 laser scans'),
        DeclareLaunchArgument('velodyne_xyz', default_value='0.4 0 0.4'),
        DeclareLaunchArgument('velodyne_rpy', default_value='0 0 0'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=create_simulation),
    ])