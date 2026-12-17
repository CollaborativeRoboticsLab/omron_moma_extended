import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
import launch_ros.actions
import pytest
import yaml
import xacro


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


def test_wrist_camera_mount_uses_custom_components():
    path = PACKAGE / 'launch' / 'wrist_camera_mount.urdf.xacro'
    root = ET.fromstring(xacro.process_file(str(path)).toxml())
    assert root.find("link[@name='tmee_spacer_link']/visual/geometry/mesh") is not None
    assert root.find("link[@name='camera_mount_link']/visual/geometry/mesh") is not None
    assert root.find("link[@name='camera_link']/visual/geometry/mesh") is not None
    assert root.find("joint[@name='tool0_to_camera_mount']/parent").get('link') == 'tmee_spacer_link'


@pytest.mark.parametrize(('family', 'gripper'), [
    ('custom', 'soft_two_fingers'), ('onrobot', 'rg2'), ('onrobot', 'rg6'), ('onrobot', 'vgc10'),
])
def test_combined_sensors_with_grippers(monkeypatch, family, gripper):
    wrapper = load_module('extended_launch', PACKAGE / 'launch' / 'simulation.launch.py')
    context = make_context(wrapper, family, gripper)
    context.launch_configurations.update({
        'simulation_extension': str(EXTENSION), 'velodyne_xyz': '0.5 0.1 0.45',
        'femtobolt_xyz': '0.5 -0.1 0.45', 'fixed_base_control': 'true', 'world': 'warehouse',
        'camera': 'true' if family == 'custom' else 'false',
    })
    share = get_package_share_directory(f'omron_moma_{family}')
    preview = load_module(f'preview_{family}', Path(share) / 'launch' / 'simulation.launch.py')
    monkeypatch.setattr(preview, 'Node', lambda **kwargs: kwargs)
    monkeypatch.setattr(launch_ros.actions, 'Node', lambda **kwargs: kwargs)
    nodes = preview.create_preview(context)
    publisher = next(node for node in nodes if isinstance(node, dict) and
                     node.get('executable') == 'robot_state_publisher')
    root = ET.fromstring(publisher['parameters'][0]['robot_description'])
    arm_visual = root.find("link[@name='link_2']/visual")
    assert arm_visual.find('geometry/mesh').get('filename').endswith('.obj')
    assert arm_visual.find('material') is None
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
    for stream, image in (('color', 'image_raw'), ('depth', 'image_rect_raw')):
        sensor = root.find(f"gazebo[@reference='camera_link']/sensor[@name='sim_wrist_{stream}']")
        for field, topic in (('topic', f'/wrist_camera/{stream}/{image}'),
                             ('camera/camera_info_topic', f'/wrist_camera/{stream}/camera_info')):
            assert sensor.findtext(field) == topic
            assert any(argument.startswith(f'{topic}@') for node in bridges
                       for argument in node.get('arguments', []))
    assert any(('/wrist_camera/depth/image_rect_raw/points', '/wrist_camera/depth/points') in
               node.get('remappings', []) for node in bridges)
    for frame in ('camera_link', 'camera_color_frame', 'camera_color_optical_frame',
                  'camera_depth_frame', 'camera_depth_optical_frame'):
        assert len(root.findall(f"link[@name='{frame}']")) == 1
    if family == 'onrobot':
        assert root.find("joint[@name='tool0_to_tmee_spacer']/parent").get('link') == 'flange'
        assert root.find("joint[@name='tool0_to_camera_mount']/parent").get('link') == 'tmee_spacer_link'
        assert root.find("joint[@name='onrobot_camera_adapter_joint']/parent").get('link') == 'camera_mount_link'
        assert root.find("joint[@name='onrobot_mount_joint']/parent").get('link') == 'onrobot_camera_adapter'
        assert root.find("joint[@name='onrobot_mount_joint']/origin").get('rpy') == '0 0 1.57079632679'
        for link in ('tmee_spacer_link', 'camera_mount_link', 'camera_link'):
            assert root.find(f"link[@name='{link}']/visual/geometry/mesh") is not None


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
    assert arguments['gripper_camera'].perform(context) == 'true'
    if family == 'custom':
        assert arguments['camera'].perform(context) == 'true'
        context.launch_configurations['gripper_camera'] = 'false'
        assert arguments['camera'].perform(context) == 'false'
    assert ('mount_xyz' in arguments) == (family == 'onrobot')
    assert rviz['condition'].evaluate(context)
    context.launch_configurations['rviz'] = 'false'
    assert not rviz['condition'].evaluate(context)
    assert rviz['arguments'] == ['-d', str(PACKAGE / 'config' / 'sensors.rviz')]


@pytest.mark.parametrize(('family', 'gripper', 'enabled'), [
    ('custom', 'soft_two_fingers', 'false'), ('onrobot', 'rg2', 'false'),
    ('custom', 'none', 'true'), ('onrobot', 'none', 'true'),
])
def test_gripper_camera_disabled(monkeypatch, family, gripper, enabled):
    wrapper = load_module('extended_launch', PACKAGE / 'launch' / 'simulation.launch.py')
    context = make_context(wrapper, family, gripper)
    context.launch_configurations.update({
        'simulation_extension': str(EXTENSION), 'gripper_camera': enabled, 'camera': 'false',
    })
    share = get_package_share_directory(f'omron_moma_{family}')
    preview = load_module(f'preview_{family}', Path(share) / 'launch' / 'simulation.launch.py')
    monkeypatch.setattr(preview, 'Node', lambda **kwargs: kwargs)
    monkeypatch.setattr(launch_ros.actions, 'Node', lambda **kwargs: kwargs)
    nodes = preview.create_preview(context)
    publisher = next(node for node in nodes if isinstance(node, dict) and
                     node.get('executable') == 'robot_state_publisher')
    root = ET.fromstring(publisher['parameters'][0]['robot_description'])
    assert root.find("gazebo[@reference='camera_link']/sensor[@name='sim_wrist_color']") is None
    assert not any('/wrist_camera/color/image_raw' in str(node.get('arguments'))
                   for node in nodes if isinstance(node, dict) and node.get('package') == 'ros_gz_bridge')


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
        '/wrist_camera/color/image_raw', '/wrist_camera/depth/image_rect_raw',
    }