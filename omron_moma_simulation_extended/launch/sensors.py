import importlib.util
import os

from ament_index_python.packages import get_package_share_directory


def configure(root, context):
    nodes = []
    for package, filename in (
            ('omron_moma_velodyne', 'velodyne.py'),
            ('omron_moma_femtobolt', 'femtobolt.py')):
        path = os.path.join(get_package_share_directory(package), 'launch', filename)
        spec = importlib.util.spec_from_file_location(f'{package}_simulation_extension', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        nodes.extend(module.configure(root, context))
    return nodes