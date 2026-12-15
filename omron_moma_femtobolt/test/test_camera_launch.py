import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch_ros.actions import Node


PATH = Path(__file__).resolve().parents[1] / 'launch' / 'camera.launch.py'
SPEC = importlib.util.spec_from_file_location('camera_launch', PATH)
camera_launch = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(camera_launch)


def test_driver_arguments_and_optional_mount():
    description = camera_launch.generate_launch_description()
    arguments = {item.name: item for item in description.entities if isinstance(item, DeclareLaunchArgument)}
    assert arguments['camera_name'].default_value[0].text == 'femtobolt'
    assert arguments['publish_mount_tf'].default_value[0].text == 'false'
    group = next(item for item in description.entities if isinstance(item, GroupAction))
    driver = next(item for item in group.get_sub_entities() if isinstance(item, IncludeLaunchDescription))
    forwarded = dict(driver.launch_arguments)
    assert {'camera_name', 'serial_number', 'usb_port', 'device_num', 'publish_tf',
            'enable_color', 'enable_depth', 'enable_point_cloud'} <= set(forwarded)
    context = LaunchContext()
    context.launch_configurations.update({'camera_name': 'front_camera', 'publish_mount_tf': 'false'})
    assert forwarded['camera_name'].perform(context) == 'front_camera'
    mount = next(item for item in description.entities if isinstance(item, Node))
    assert not mount.condition.evaluate(context)
    context.launch_configurations['publish_mount_tf'] = 'true'
    assert mount.condition.evaluate(context)