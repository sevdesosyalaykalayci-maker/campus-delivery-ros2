"""
Robot sizes and LiDAR ranges, read from the one place each is defined.

* Body [length, width] incl. wheels: ``campus_delivery_navigation/config/robots.yaml`` (``body``).
* Nav2 footprint polygon (body + 3 cm): same file (``footprint``).
* LiDAR maximum range: the robot's URDF (``<ns>.urdf.xacro``, ``<xacro:lidar range_max=...>``).

Each user adds its own margin on top of the body instead of keeping a copy of the numbers:
the scan filter cuts out the body + SCAN_FILTER_MARGIN on every side, so rays that graze
the other robot's edges or wheels are removed too.
"""
import ast
import os
import re

import yaml

SCAN_FILTER_MARGIN = 0.10   # m per side, on top of the body (robot_scan_filter, map_merger)


def _share(pkg):
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory(pkg)


def _robots_yaml(path=None):
    path = path or os.path.join(_share('campus_delivery_navigation'), 'config', 'robots.yaml')
    with open(path) as f:
        return yaml.safe_load(f)


def body(ns, robots_yaml=None):
    """Return the real body size [m] as (length, width), incl. wheels, without margin."""
    length, width = _robots_yaml(robots_yaml)[ns]['body']
    return float(length), float(width)


def scan_filter_box(ns, robots_yaml=None, margin=SCAN_FILTER_MARGIN):
    """Box (length, width) [m] cut out of the other robots' scans: body + margin per side."""
    length, width = body(ns, robots_yaml)
    return round(length + 2 * margin, 3), round(width + 2 * margin, 3)


def footprint_half_width(ns, robots_yaml=None):
    """Half width [m] of the Nav2 footprint polygon: the robot fits where obstacles are farther."""
    poly = _robots_yaml(robots_yaml)[ns]['footprint']
    if isinstance(poly, str):
        poly = ast.literal_eval(poly)
    return float(min(max(abs(p[1]) for p in poly), max(abs(p[0]) for p in poly)))


def laser_range(ns, urdf=None):
    """Return the maximum LiDAR range [m] from the robot's URDF (xacro)."""
    import xacro
    urdf = urdf or os.path.join(_share('campus_delivery_description'), 'urdf', f'{ns}.urdf.xacro')
    xml = xacro.process_file(urdf, mappings={'namespace': ns}).toxml()
    found = re.findall(r'<range>\s*<min>[^<]*</min>\s*<max>([^<]+)</max>', xml)
    if not found:
        raise ValueError(f'{urdf}: no <range><max> in a sensor')
    return float(found[0])
