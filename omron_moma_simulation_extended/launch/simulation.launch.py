import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def create_simulation(context):
    family = LaunchConfiguration('gripper_family').perform(context)
    gripper = LaunchConfiguration('gripper').perform(context)
    grippers = {'custom': ('none', 'soft_two_fingers'), 'onrobot': ('none', 'rg2', 'rg6', 'vgc10')}
    if family not in grippers:
        raise ValueError(f'Unsupported gripper family: {family}')
    if gripper not in grippers[family]:
        raise ValueError(f'Unsupported gripper {gripper} for {family}; choose {", ".join(grippers[family])}')
    share = get_package_share_directory('omron_moma_simulation_extended')
    arguments = {name: LaunchConfiguration(name) for name in (
        'gui', 'world', 'randomize_boxes', 'box_seed', 'randomize_objects', 'object_seed',
        'fixed_base_control', 'mobile_base_control', 'lidar', 'docking',
        'dock_x', 'dock_y', 'dock_yaw', 'x', 'y', 'z', 'yaw', 'gripper',
        'velodyne_xyz', 'velodyne_rpy', 'femtobolt_xyz', 'femtobolt_rpy', 'gripper_camera',
    )}
    if family == 'custom':
        arguments['camera'] = LaunchConfiguration('gripper_camera') if gripper == 'soft_two_fingers' else 'false'
    else:
        for name in ('mount_xyz', 'mount_rpy', 'tcp_xyz', 'tcp_rpy'):
            arguments[name] = LaunchConfiguration(name)
    arguments['simulation_extension'] = os.path.join(share, 'launch', 'sensors.py')
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory(f'omron_moma_{family}'), 'launch', 'simulation.launch.py')),
            launch_arguments=arguments.items()),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', os.path.join(share, 'config', 'sensors.rviz')],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    defaults = {
        'gripper_family': 'onrobot', 'gripper': 'none', 'gui': 'true', 'rviz': 'true',
        'world': 'empty', 'randomize_boxes': 'false', 'box_seed': '',
        'randomize_objects': 'false', 'object_seed': '', 'fixed_base_control': 'false',
        'mobile_base_control': 'false', 'lidar': 'false', 'gripper_camera': 'true',
        'docking': 'false', 'dock_x': '0.0', 'dock_y': '0.0', 'dock_yaw': '0.0',
        'mount_xyz': '0 0 0', 'mount_rpy': '0 0 1.57079632679', 'tcp_xyz': '0 0 0', 'tcp_rpy': '0 0 0',
        'x': '0.0', 'y': '0.0', 'z': '0.0', 'yaw': '0.0',
        'velodyne_xyz': '0.4 0 0.4', 'velodyne_rpy': '0 0 0',
        'femtobolt_xyz': '0.4 -0.15 0.4', 'femtobolt_rpy': '0 0 0',
    }
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        OpaqueFunction(function=create_simulation),
    ])