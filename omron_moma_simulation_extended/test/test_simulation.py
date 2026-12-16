import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
import launch_ros.actions
import pytest
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
EXTENSION = PACKAGE / 'launch' / 'sensors.py'


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def make_context(wrapper, family, gripper):
    context = LaunchContext()
    for action in wrapper.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = ''.join(part.text for part in action.default_value)
    context.launch_configurations.update({'gripper_family': family, 'gripper': gripper})
    return context


@pytest.mark.parametrize(('family', 'gripper'), [
    ('custom', 'soft_two_fingers'), ('onrobot', 'rg2'), ('onrobot', 'rg6'), ('onrobot', 'vgc10'),
])
def test_combined_sensors_with_grippers(monkeypatch, family, gripper):
    wrapper = load_module('extended_launch', PACKAGE / 'launch' / 'simulation.launch.py')
    context = make_context(wrapper, family, gripper)
    context.launch_configurations.update({
        'simulation_extension': str(EXTENSION), 'velodyne_xyz': '0.5 0.1 0.45',
        'femtobolt_xyz': '0.5 -0.1 0.45', 'fixed_base_control': 'true', 'world': 'warehouse',
    })
    share = get_package_share_directory(f'omron_moma_{family}')
    preview = load_module(f'preview_{family}', Path(share) / 'launch' / 'simulation.launch.py')
    monkeypatch.setattr(preview, 'Node', lambda **kwargs: kwargs)
    monkeypatch.setattr(launch_ros.actions, 'Node', lambda **kwargs: kwargs)
    nodes = preview.create_preview(context)
    publisher = next(node for node in nodes if isinstance(node, dict) and
                     node.get('executable') == 'robot_state_publisher')
    root = ET.fromstring(publisher['parameters'][0]['robot_description'])
    assert root.find("joint[@name='controlbox_to_velodyne']/origin").get('xyz') == '0.5 0.1 0.45'
    assert root.find("joint[@name='controlbox_to_femtobolt']/origin").get('xyz') == '0.5 -0.1 0.45'
    assert root.find("gazebo[@reference='controlbox']/sensor[@name='sim_velodyne']") is not None
    assert root.find("gazebo[@reference='controlbox']/sensor[@name='sim_femtobolt_color']") is not None
    assert root.find("gazebo[@reference='controlbox']/sensor[@name='sim_femtobolt_depth']") is not None
    assert root.find("ros2_control[@name='GazeboSimSystem']") is not None
    assert dict(nodes[1].launch_arguments)['render_sensors'] == 'true'
    assert dict(nodes[1].launch_arguments)['world'].perform(context) == 'warehouse'
    bridges = [node for node in nodes if isinstance(node, dict) and node.get('package') == 'ros_gz_bridge']
    assert any('/velodyne_points' in str(node.get('remappings')) for node in bridges)
    assert any('/femtobolt/depth/points' in str(node.get('remappings')) for node in bridges)
    assert any('/femtobolt/color/image_raw' in str(node.get('arguments')) for node in bridges)


@pytest.mark.parametrize(('family', 'gripper'), [('custom', 'soft_two_fingers'), ('onrobot', 'rg2')])
def test_wrapper_forwards_options_and_rviz(monkeypatch, family, gripper):
    wrapper = load_module('extended_launch', PACKAGE / 'launch' / 'simulation.launch.py')
    def package_share(name):
        if name == 'omron_moma_simulation_extended':
            return str(PACKAGE)
        return get_package_share_directory(name)
    monkeypatch.setattr(wrapper, 'get_package_share_directory', package_share)
    monkeypatch.setattr(wrapper, 'Node', lambda **kwargs: kwargs)
    context = make_context(wrapper, family, gripper)
    context.launch_configurations.update({'world': 'warehouse', 'fixed_base_control': 'true'})
    include, rviz = wrapper.create_simulation(context)
    assert isinstance(include, IncludeLaunchDescription)
    arguments = dict(include.launch_arguments)
    assert arguments['simulation_extension'] == str(EXTENSION)
    for name in ('world', 'gripper', 'fixed_base_control', 'velodyne_xyz', 'femtobolt_xyz'):
        assert arguments[name].perform(context) == context.launch_configurations[name]
    assert ('camera' in arguments) == (family == 'custom')
    assert ('mount_xyz' in arguments) == (family == 'onrobot')
    assert rviz['condition'].evaluate(context)
    context.launch_configurations['rviz'] = 'false'
    assert not rviz['condition'].evaluate(context)
    assert rviz['arguments'] == ['-d', str(PACKAGE / 'config' / 'sensors.rviz')]


@pytest.mark.parametrize(('family', 'gripper'), [('custom', 'rg2'), ('onrobot', 'soft_two_fingers'), ('bad', 'none')])
def test_invalid_gripper_family_or_gripper(family, gripper):
    wrapper = load_module('extended_launch', PACKAGE / 'launch' / 'simulation.launch.py')
    with pytest.raises(ValueError):
        wrapper.create_simulation(make_context(wrapper, family, gripper))


def test_rviz_topics():
    with (PACKAGE / 'config' / 'sensors.rviz').open() as config_file:
        config = yaml.safe_load(config_file)
    displays = config['Visualization Manager']['Displays']
    assert {display['Topic']['Value'] for display in displays if 'Topic' in display} == {
        '/velodyne_points', '/femtobolt/depth/points',
        '/femtobolt/color/image_raw', '/femtobolt/depth/image_raw',
    }