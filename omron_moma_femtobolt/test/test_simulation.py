import importlib.util
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchContext
import launch_ros.actions
import pytest
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
EXTENSION = PACKAGE / 'launch' / 'femtobolt.py'


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def assert_sensor_description(root, nodes):
    joint = root.find("joint[@name='controlbox_to_femtobolt']")
    assert joint.find('origin').get('xyz') == '0.5 0.1 0.45'
    assert joint.find('origin').get('rpy') == '0 0 0.1'
    for stream, sensor_type, width, height in (
            ('color', 'camera', '1280', '720'), ('depth', 'depth_camera', '640', '576')):
        sensor = root.find(f"gazebo[@reference='controlbox']/sensor[@name='sim_femtobolt_{stream}']")
        assert sensor.get('type') == sensor_type
        assert sensor.findtext('pose') == '0.5 0.1 0.45 0 0 0.1'
        assert sensor.findtext('topic') == f'/femtobolt/{stream}/image_raw'
        assert sensor.findtext('camera/camera_info_topic') == f'/femtobolt/{stream}/camera_info'
        assert sensor.findtext('gz_frame_id') == f'femtobolt_{stream}_optical_frame'
        assert sensor.findtext('camera/image/width') == width
        assert sensor.findtext('camera/image/height') == height
        assert root.find(f"joint[@name='femtobolt_{stream}_optical_joint']/child").get('link') == (
            f'femtobolt_{stream}_optical_frame')
    depth_joint = root.find("joint[@name='femtobolt_depth_joint']")
    assert depth_joint.find('parent').get('link') == 'femtobolt_link'
    assert depth_joint.find('child').get('link') == 'femtobolt_depth_frame'
    assert depth_joint.find('origin') is None
    assert root.find("joint[@name='femtobolt_depth_optical_joint']/parent").get('link') == 'femtobolt_depth_frame'
    optical_rotation = root.find("joint[@name='femtobolt_depth_optical_joint']/origin").get('rpy')
    assert [float(value) for value in optical_rotation.split()] == pytest.approx([-math.pi / 2, 0, -math.pi / 2])
    bridges = [node for node in nodes if isinstance(node, dict) and node.get('package') == 'ros_gz_bridge'
               and any(argument.startswith('/femtobolt/') for argument in node['arguments'])]
    assert len(bridges) == 2
    assert bridges[1]['remappings'] == [('/femtobolt/depth/image_raw/points', '/femtobolt/depth/points')]
    assert bridges[1]['parameters'] == [{'override_frame_id': 'femtobolt_depth_frame'}]


@pytest.mark.parametrize('variant', ['onrobot', 'custom'])
def test_extension_with_moma_simulation(monkeypatch, variant):
    try:
        share = get_package_share_directory(f'omron_moma_{variant}')
    except PackageNotFoundError:
        pytest.skip(f'Optional {variant} simulation package is not installed')
    preview = load_module(f'preview_{variant}', Path(share) / 'launch' / 'simulation.launch.py')
    monkeypatch.setattr(preview, 'Node', lambda **kwargs: kwargs)
    monkeypatch.setattr(launch_ros.actions, 'Node', lambda **kwargs: kwargs)
    context = LaunchContext()
    context.launch_configurations.update({
        'gripper': 'none', 'world': 'empty', 'fixed_base_control': 'false',
        'mobile_base_control': 'false', 'lidar': 'false', 'camera': 'false',
        'docking': 'false', 'simulation_extension': str(EXTENSION),
        'femtobolt_xyz': '0.5 0.1 0.45', 'femtobolt_rpy': '0 0 0.1',
        'mount_xyz': '0 0 0', 'mount_rpy': '0 0 0', 'tcp_xyz': '0 0 0', 'tcp_rpy': '0 0 0',
    })
    nodes = preview.create_preview(context)
    publisher = next(node for node in nodes if isinstance(node, dict) and
                     node.get('executable') == 'robot_state_publisher')
    assert_sensor_description(ET.fromstring(publisher['parameters'][0]['robot_description']), nodes)
    assert dict(nodes[1].launch_arguments)['render_sensors'] == 'true'


@pytest.mark.parametrize('lidar', [False, True])
def test_standalone_simulation(monkeypatch, lidar):
    preview = load_module('standalone_preview', PACKAGE / 'launch' / 'simulation.launch.py')
    def package_share(name):
        if name == 'omron_moma_femtobolt':
            return str(PACKAGE)
        return get_package_share_directory(name)
    monkeypatch.setattr(preview, 'get_package_share_directory', package_share)
    monkeypatch.setattr(preview, 'Node', lambda **kwargs: kwargs)
    monkeypatch.setattr(launch_ros.actions, 'Node', lambda **kwargs: kwargs)
    context = LaunchContext()
    context.launch_configurations.update({
        'world': 'empty', 'lidar': str(lidar).lower(),
        'femtobolt_xyz': '0.5 0.1 0.45', 'femtobolt_rpy': '0 0 0.1',
    })
    nodes = preview.create_simulation(context)
    publisher = next(node for node in nodes if isinstance(node, dict) and
                     node.get('executable') == 'robot_state_publisher')
    root = ET.fromstring(publisher['parameters'][0]['robot_description'])
    assert_sensor_description(root, nodes)
    assert (root.find("gazebo/sensor[@name='sim_scan']") is not None) == lidar
    assert dict(nodes[1].launch_arguments)['render_sensors'] == 'true'
    rviz = next(node for node in nodes if isinstance(node, dict) and node.get('package') == 'rviz2')
    context.launch_configurations['rviz'] = 'true'
    assert rviz['condition'].evaluate(context)
    context.launch_configurations['rviz'] = 'false'
    assert not rviz['condition'].evaluate(context)
    assert rviz['arguments'] == ['-d', str(PACKAGE / 'config' / 'femtobolt.rviz')]
    with (PACKAGE / 'config' / 'femtobolt.rviz').open() as config_file:
        config = yaml.safe_load(config_file)
    displays = config['Visualization Manager']['Displays']
    assert {(display['Class'], display['Topic']['Value']) for display in displays if 'Topic' in display} == {
        ('rviz_default_plugins/PointCloud2', '/femtobolt/depth/points'),
        ('rviz_default_plugins/Image', '/femtobolt/color/image_raw'),
        ('rviz_default_plugins/Image', '/femtobolt/depth/image_raw'),
    }


@pytest.mark.parametrize('value', ['1 2', '1 2 nan', '1 2 three'])
def test_invalid_mount_rejected(value):
    extension = load_module('femtobolt', EXTENSION)
    context = LaunchContext()
    context.launch_configurations['femtobolt_xyz'] = value
    with pytest.raises(ValueError, match='femtobolt_xyz'):
        extension.configure(ET.fromstring('<robot><link name="controlbox"/></robot>'), context)


def test_missing_or_duplicate_link_rejected():
    extension = load_module('femtobolt', EXTENSION)
    for robot in ('<robot/>', '<robot><link name="controlbox"/><link name="femtobolt_link"/></robot>'):
        with pytest.raises(ValueError):
            extension.configure(ET.fromstring(robot), LaunchContext())