"""Load config/floors.yaml and resolve its paths."""
import os

import yaml

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))


def package_root():
    """Source tree root, or the installed share directory when running from an install."""
    if os.path.exists(os.path.join(PKG_ROOT, 'config', 'floors.yaml')):
        return PKG_ROOT
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory('pathsense_description')
    except Exception:       # pragma: no cover
        return PKG_ROOT


def load_floors(path=None, root=None):
    root = root or package_root()
    path = path or os.path.join(root, 'config', 'floors.yaml')
    cfg = yaml.safe_load(open(path))
    for fl in cfg['floors']:
        for k in ('world', 'hand_graph', 'prior_map', 'gt_map', 'auto_graph'):
            if k in fl and not os.path.isabs(fl[k]):
                fl[k] = os.path.join(root, fl[k])
    cfg['by_name'] = {fl['name']: fl for fl in cfg['floors']}
    cfg['root'] = root
    return cfg
