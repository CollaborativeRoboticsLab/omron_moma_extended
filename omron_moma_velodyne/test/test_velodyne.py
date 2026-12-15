import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchContext
import launch_ros.actions
import pytest
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
EXTENSION = PACKAGE / 'launch' / 'velodyne.py'


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def context_for_variant(variant):
    context = LaunchContext()
    context.launch_configurations.update({
        'gripper': 'none', 'world': 'empty', 'fixed_base_control': 'false',
        'mobile_base_control': 'false', 'lidar': 'false', 'camera': 'false',
        'docking': 'false', 'velodyne_xyz': '0.5 0.1 0.45',
        'velodyne_rpy': '0 0 0.1', 'simulation_extension': str(EXTENSION),
        'mount_xyz': '0 0 0', 'mount_rpy': '0 0 0',
        'tcp_xyz': '0 0 0', 'tcp_rpy': '0 0 0',
    })
    return context


@pytest.mark.parametrize('variant', ['onrobot', 'custom'])
def test_extension_adds_sensor_to_moma_description(monkeypatch, variant):
    try:
        share = get_package_share_directory(f'omron_moma_{variant}')
    except PackageNotFoundError:
        pytest.skip(f'Optional {variant} simulation package is not installed')
    launch_path = Path(share) / 'launch' / 'simulation.launch.py'
    preview = load_module(f'preview_{variant}', launch_path)
    monkeypatch.setattr(preview, 'Node', lambda **kwargs: kwargs)
    monkeypatch.setattr(launch_ros.actions, 'Node', lambda **kwargs: kwargs)
    nodes = preview.create_preview(context_for_variant(variant))
    publisher = next(node for node in nodes if isinstance(node, dict) and
                     node.get('executable') == 'robot_state_publisher')
    root = ET.fromstring(publisher['parameters'][0]['robot_description'])
    joint = root.find("joint[@name='controlbox_to_velodyne']")
    sensor = root.find("gazebo[@reference='controlbox']/sensor[@name='sim_velodyne']")
    assert joint.find('parent').get('link') == 'controlbox'
    assert joint.find('child').get('link') == 'velodyne'
    assert joint.find('origin').get('xyz') == '0.5 0.1 0.45'
    assert joint.find('origin').get('rpy') == '0 0 0.1'
    visuals = root.findall("link[@name='velodyne']/visual")
    assert {visual.get('name') for visual in visuals} == {'velodyne_base', 'velodyne_window', 'velodyne_top'}
    assert len({visual.find('material/color').get('rgba') for visual in visuals}) == 2
    assert sensor.findtext('pose') == '0.5 0.1 0.45 0 0 0.1'
    assert sensor.findtext('gz_frame_id') == 'velodyne'
    assert sensor.findtext('lidar/scan/horizontal/samples') == '1800'
    assert sensor.findtext('lidar/scan/vertical/samples') == '16'
    assert root.find("gazebo/sensor[@name='sim_scan']") is None
    assert dict(nodes[1].launch_arguments)['render_sensors'] == 'true'
    bridge = next(node for node in nodes if isinstance(node, dict) and
                  node.get('package') == 'ros_gz_bridge')
    assert bridge['remappings'] == [('/sim_lidar/velodyne/points', '/velodyne_points')]
    assert bridge['parameters'] == [{'override_frame_id': 'velodyne'}]


@pytest.mark.parametrize('lidar', [False, True])
def test_standalone_launch_does_not_require_gripper_packages(monkeypatch, lidar):
    preview = load_module('standalone_preview', PACKAGE / 'launch' / 'simulation.launch.py')
    def package_share(name):
        assert name not in ('omron_moma_onrobot', 'omron_moma_custom')
        if name == 'omron_moma_velodyne':
            return str(PACKAGE)
        return get_package_share_directory(name)
    monkeypatch.setattr(preview, 'get_package_share_directory', package_share)
    monkeypatch.setattr(preview, 'Node', lambda **kwargs: kwargs)
    monkeypatch.setattr(launch_ros.actions, 'Node', lambda **kwargs: kwargs)
    context = LaunchContext()
    context.launch_configurations.update({'world': 'empty', 'lidar': str(lidar).lower()})
    nodes = preview.create_simulation(context)
    publisher = next(node for node in nodes if isinstance(node, dict) and
                     node.get('executable') == 'robot_state_publisher')
    root = ET.fromstring(publisher['parameters'][0]['robot_description'])
    assert root.find("joint[@name='controlbox_to_velodyne']") is not None
    assert root.find("gazebo[@reference='controlbox']/sensor[@name='sim_velodyne']") is not None
    assert (root.find("gazebo/sensor[@name='sim_scan']") is not None) == lidar
    assert dict(nodes[1].launch_arguments)['render_sensors'] == 'true'
    rviz = next(node for node in nodes if isinstance(node, dict) and node.get('package') == 'rviz2')
    context.launch_configurations['rviz'] = 'true'
    assert rviz['condition'].evaluate(context)
    context.launch_configurations['rviz'] = 'false'
    assert not rviz['condition'].evaluate(context)
    with (PACKAGE / 'config' / 'velodyne.rviz').open() as config_file:
        config = yaml.safe_load(config_file)
    displays = config['Visualization Manager']['Displays']
    assert any(display['Class'] == 'rviz_default_plugins/PointCloud2' and
               display['Topic']['Value'] == '/velodyne_points' for display in displays)


@pytest.mark.parametrize('value', ['1 2', '1 2 nan', '1 2 three'])
def test_invalid_mount_rejected(value):
    extension = load_module('velodyne', EXTENSION)
    context = LaunchContext()
    context.launch_configurations['velodyne_xyz'] = value
    with pytest.raises(ValueError, match='velodyne_xyz'):
        extension.configure(ET.fromstring('<robot><link name="controlbox"/></robot>'), context)