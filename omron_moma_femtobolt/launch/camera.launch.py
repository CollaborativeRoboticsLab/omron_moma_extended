from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    driver_arguments = {
        'camera_name': 'femtobolt',
        'serial_number': '',
        'usb_port': '',
        'device_num': '1',
        'enable_color': 'true',
        'enable_depth': 'true',
        'enable_ir': 'true',
        'enable_point_cloud': 'true',
        'enable_colored_point_cloud': 'false',
        'depth_registration': 'false',
        'publish_tf': 'true',
    }
    mount_arguments = {
        'publish_mount_tf': 'false',
        'parent_frame': 'base_link',
        'mount_x': '0.0',
        'mount_y': '0.0',
        'mount_z': '0.0',
        'mount_roll': '0.0',
        'mount_pitch': '0.0',
        'mount_yaw': '0.0',
    }
    declarations = [DeclareLaunchArgument(name, default_value=value)
                    for name, value in {**driver_arguments, **mount_arguments}.items()]
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('orbbec_camera'), 'launch', 'femto_bolt.launch.py',
        ])),
        launch_arguments={name: LaunchConfiguration(name) for name in driver_arguments}.items(),
    )
    mount = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=[
            '--x', LaunchConfiguration('mount_x'), '--y', LaunchConfiguration('mount_y'),
            '--z', LaunchConfiguration('mount_z'), '--roll', LaunchConfiguration('mount_roll'),
            '--pitch', LaunchConfiguration('mount_pitch'), '--yaw', LaunchConfiguration('mount_yaw'),
            '--frame-id', LaunchConfiguration('parent_frame'),
            '--child-frame-id', [LaunchConfiguration('camera_name'), '_link'],
        ],
        condition=IfCondition(LaunchConfiguration('publish_mount_tf')),
    )
    return LaunchDescription([*declarations, GroupAction([driver]), mount])