#!/usr/bin/env python3
"""
Generate worlds/south_campus.sdf from config/campus_layout.yaml.

Usage (from the package directory):
    python3 scripts/generate_world.py [layout.yaml] [out.sdf]

The world's <spherical_coordinates> (for the robots' GNSS) come from the campus frame origin
in data/campus_frame.yaml.  Buildings may carry a yaw as 6th value.  Walls named hedge_* (edges
of non-drivable ground), steps_* (stairs), lamp_* (lamp posts), bin_* (litter bins) and
bollard_* are grouped into one model per kind, the benches too.  If
worlds/textures/south_campus_ground.jpg exists (tools/ground_texture.py), it is stretched over
the boundary as the ground.
"""
import math
import pathlib
import sys

import yaml

PKG = pathlib.Path(__file__).resolve().parent.parent
GROUND_TEXTURE = 'textures/south_campus_ground.jpg'      # relative to the world file
WALL_GROUPS = {'hedge_': ('hedges', '0.18 0.38 0.14 1'),
               'steps_': ('steps', '0.62 0.6 0.55 1')}
# street furniture (tools/street_furniture.py) and bollards: one model per kind, the
# collision is the wall's box (what the map has), the visuals are the object
FURNITURE_GROUPS = {'lamp_': 'street_lamps', 'bin_': 'litter_bins', 'bollard_': 'bollards'}
CONCRETE, WOOD, DARK = '0.62 0.62 0.6 1', '0.55 0.36 0.18 1', '0.22 0.23 0.25 1'


def mat(rgba, emissive=None):
    e = f'<emissive>{emissive}</emissive>' if emissive else ''
    return f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>{e}</material>'


def at(x, y, yaw, u, v, z):
    """Pose string of a part at (u, v, z) in the frame of an object at (x, y, yaw)."""
    c, s = math.cos(yaw), math.sin(yaw)
    return f'<pose>{x + u * c - v * s:.3f} {y + u * s + v * c:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>'


def bx(sx, sy, sz):
    return f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'


def cyl(r, length):
    return (f'<geometry><cylinder><radius>{r}</radius><length>{length}</length></cylinder>'
            '</geometry>')


def vis(name, pose, geom, material):
    return f'\n        <visual name="{name}">{pose}{geom}{material}</visual>'


def furniture_parts(kind, i, x, y, yaw, size, h):
    """Visuals of one lamp post / litter bin / bollard (its collision is the wall box)."""
    if kind == 'lamp_':                       # pole, arm over the road (+u), lamp head
        return (vis(f'pole{i}', at(x, y, yaw, 0, 0, h / 2), cyl(0.06, h), mat(DARK))
                + vis(f'foot{i}', at(x, y, yaw, 0, 0, 0.15), cyl(0.1, 0.3), mat(DARK))
                + vis(f'arm{i}', at(x, y, yaw, 0.35, 0, h - 0.08), bx(0.7, 0.05, 0.05),
                      mat(DARK))
                + vis(f'head{i}', at(x, y, yaw, 0.7, 0, h - 0.14), bx(0.42, 0.2, 0.08),
                      mat('1 0.95 0.75 1', '1 0.9 0.6 1')))
    if kind == 'bin_':                        # green body, dark lid
        return (vis(f'body{i}', at(x, y, yaw, 0, 0, (h - 0.06) / 2), bx(size, size, h - 0.06),
                    mat('0.13 0.36 0.2 1'))
                + vis(f'lid{i}', at(x, y, yaw, 0, 0, h - 0.03),
                      bx(size + 0.04, size + 0.04, 0.06), mat(DARK)))
    return (vis(f'post{i}', at(x, y, yaw, 0, 0, h / 2), bx(size, size, h), mat(CONCRETE))
            + vis(f'band{i}', at(x, y, yaw, 0, 0, h - 0.18), bx(size + 0.01, size + 0.01, 0.1),
                  mat('0.95 0.75 0.05 1')))


def furniture_group(name, kind, items):
    """One static model with a box collision per item and the item's visuals."""
    elems = []
    for i, (x, y, yaw, length, size, h) in enumerate(items):
        elems.append(f'\n        <collision name="c{i}">{at(x, y, yaw, 0, 0, h / 2)}'
                     f'{bx(length, size, h)}</collision>'
                     + furniture_parts(kind, i, x, y, yaw, size, h))
    return f"""
    <model name="{name}">
      <static>true</static>
      <link name="link">{''.join(elems)}
      </link>
    </model>"""


def benches_model(benches):
    """
    Benches in one model; the collision of each is the 1.6 x 0.5 x 0.8 m block of the map.

    Visually a concrete base up to the seat (agile's scan plane, 0.29 m, sees the whole
    footprint), a wooden seat,
    backrest and arm rests (heavy's, 0.51 m, sees the back and both ends).
    """
    elems = []
    for i, (x, y, yaw) in enumerate(benches):
        elems.append(
            f'\n        <collision name="c{i}">{at(x, y, yaw, 0, 0, 0.4)}{bx(1.6, 0.5, 0.8)}'
            '</collision>'
            + vis(f'base{i}', at(x, y, yaw, 0, 0, 0.21), bx(1.6, 0.5, 0.42), mat(CONCRETE))
            + vis(f'seat{i}', at(x, y, yaw, 0, 0.02, 0.445), bx(1.6, 0.46, 0.05), mat(WOOD))
            + vis(f'back{i}', at(x, y, yaw, 0, -0.215, 0.68), bx(1.6, 0.07, 0.42), mat(WOOD))
            + vis(f'arm_l{i}', at(x, y, yaw, -0.765, 0, 0.6), bx(0.07, 0.5, 0.26), mat(DARK))
            + vis(f'arm_r{i}', at(x, y, yaw, 0.765, 0, 0.6), bx(0.07, 0.5, 0.26), mat(DARK)))
    return f"""
    <model name="benches">
      <static>true</static>
      <link name="link">{''.join(elems)}
      </link>
    </model>"""


def box(name, x, y, z, yaw, sx, sy, sz, rgba):
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>
      </link>
    </model>"""


def box_group(name, boxes, rgba):
    """One static model with a box collision + visual per (x, y, z, yaw, sx, sy, sz)."""
    elems = []
    for i, (x, y, z, yaw, sx, sy, sz) in enumerate(boxes):
        pose = f'<pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>'
        geom = f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
        elems.append(f"""
        <collision name="c{i}">{pose}{geom}</collision>
        <visual name="v{i}">{pose}{geom}
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>""")
    return f"""
    <model name="{name}">
      <static>true</static>
      <link name="link">{''.join(elems)}
      </link>
    </model>"""


def ground(b, textured):
    """Ground plane; textured over the boundary rectangle when the texture exists."""
    collision = """
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>"""
    if not textured:
        return f"""
    <model name="ground">
      <static>true</static>
      <link name="link">{collision}
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry>
          <material><ambient>0.55 0.55 0.55 1</ambient><diffuse>0.55 0.55 0.55 1</diffuse></material></visual>
      </link>
    </model>"""
    w, h = b['x_max'] - b['x_min'], b['y_max'] - b['y_min']
    cx, cy = (b['x_max'] + b['x_min']) / 2, (b['y_max'] + b['y_min']) / 2
    return f"""
    <model name="ground">
      <static>true</static>
      <link name="link">{collision}
        <visual name="campus"><pose>{cx:.3f} {cy:.3f} 0 0 0 0</pose>
          <geometry><plane><normal>0 0 1</normal><size>{w:.3f} {h:.3f}</size></plane></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>
            <pbr><metal><albedo_map>{GROUND_TEXTURE}</albedo_map><roughness>0.95</roughness><metalness>0</metalness></metal></pbr>
          </material></visual>
        <visual name="outside"><pose>0 0 -0.02 0 0 0</pose>
          <geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry>
          <material><ambient>0.35 0.33 0.25 1</ambient><diffuse>0.35 0.33 0.25 1</diffuse></material></visual>
      </link>
    </model>"""


TREE_CROWNS = (   # by tree index: round, tall (cypress-like), wide double crown
    ('<sphere><radius>1.6</radius></sphere>', 3.8, '0.1 0.5 0.15 1', ''),
    ('<ellipsoid><radii>1.0 1.0 2.6</radii></ellipsoid>', 4.6, '0.08 0.36 0.14 1', ''),
    ('<sphere><radius>1.4</radius></sphere>', 3.6, '0.2 0.55 0.12 1',
     '<sphere><radius>1.1</radius></sphere>'),
)


def tree(name, x, y, i=0):
    """Trunk r 0.25 m (collision, what the LiDARs and the map see) and a crown above 2 m."""
    geom, z, colour, extra = TREE_CROWNS[i % len(TREE_CROWNS)]
    top = (f"""
        <visual name="crown2"><pose>0.4 0.3 4.9 0 0 0</pose><geometry>{extra}</geometry>
          {mat(colour)}</visual>""" if extra else '')
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0 0 0 0</pose>
      <link name="link">
        <collision name="trunk_c"><pose>0 0 1.5 0 0 0</pose>
          <geometry><cylinder><radius>0.25</radius><length>3.0</length></cylinder></geometry></collision>
        <visual name="trunk"><pose>0 0 1.5 0 0 0</pose>
          <geometry><cylinder><radius>0.25</radius><length>3.0</length></cylinder></geometry>
          <material><ambient>0.4 0.25 0.1 1</ambient><diffuse>0.4 0.25 0.1 1</diffuse></material></visual>
        <visual name="crown"><pose>0 0 {z} 0 0 0</pose>
          <geometry>{geom}</geometry>
          <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material></visual>{top}
      </link>
    </model>"""


def marker(name, x, y, rgba):
    """Flat visual-only disc showing a delivery location (no collision)."""
    return f"""
    <model name="loc_{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0.005 0 0 0</pose>
      <link name="link">
        <visual name="v"><geometry><cylinder><radius>0.5</radius><length>0.01</length></cylinder></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>
      </link>
    </model>"""


def campus_origin():
    """{'lat', 'lon'} of the campus frame origin (data/campus_frame.yaml), None without it."""
    frame = PKG / 'data' / 'campus_frame.yaml'
    return yaml.safe_load(frame.read_text())['origin'] if frame.is_file() else None


def generate(layout, textured=False, origin=None):
    origin = origin or campus_origin()
    parts = []
    b = layout['boundary']
    w, h = b['x_max'] - b['x_min'], b['y_max'] - b['y_min']
    cx, cy = (b['x_max'] + b['x_min']) / 2, (b['y_max'] + b['y_min']) / 2
    t, hh, grey = 0.3, b['height'], '0.7 0.7 0.7 1'
    parts += [
        box('boundary_n', cx, b['y_max'], hh / 2, 0, w, t, hh, grey),
        box('boundary_s', cx, b['y_min'], hh / 2, 0, w, t, hh, grey),
        box('boundary_e', b['x_max'], cy, hh / 2, 0, t, h, hh, grey),
        box('boundary_w', b['x_min'], cy, hh / 2, 0, t, h, hh, grey),
    ]
    for name, (x, y, sx, sy, sz, *rest) in layout.get('buildings', {}).items():
        colour = '0.85 0.3 0.2 1' if name == 'distribution_center' else '0.8 0.75 0.65 1'
        parts.append(box(name, x, y, sz / 2, rest[0] if rest else 0.0, sx, sy, sz, colour))
    groups = {prefix: [] for prefix in WALL_GROUPS}
    furniture = {prefix: [] for prefix in FURNITURE_GROUPS}
    for name, (x1, y1, x2, y2, th, sz) in layout.get('walls', {}).items():
        length = math.hypot(x2 - x1, y2 - y1)
        yaw = math.atan2(y2 - y1, x2 - x1)
        geom = ((x1 + x2) / 2, (y1 + y2) / 2, sz / 2, yaw, length + th, th, sz)
        prefix = next((p for p in WALL_GROUPS if name.startswith(p)), None)
        kind = next((p for p in FURNITURE_GROUPS if name.startswith(p)), None)
        if prefix:
            groups[prefix].append(geom)
        elif kind:
            furniture[kind].append(((x1 + x2) / 2, (y1 + y2) / 2, yaw, length + th, th, sz))
        else:
            parts.append(box(name, *geom, '0.6 0.6 0.55 1'))
    for prefix, boxes in groups.items():
        if boxes:
            parts.append(box_group(WALL_GROUPS[prefix][0], boxes, WALL_GROUPS[prefix][1]))
    for kind, items in furniture.items():
        if items:
            parts.append(furniture_group(FURNITURE_GROUPS[kind], kind, items))
    for i, (x, y) in enumerate(layout.get('trees', [])):
        parts.append(tree(f'tree_{i}', x, y, i))
    if layout.get('benches'):
        parts.append(benches_model(layout['benches']))
    for name, loc in layout.get('locations', {}).items():
        x, y, _ = loc['pose']
        colour = '0.9 0.2 0.2 1' if name == 'distribution_center' else '0.2 0.8 0.2 1'
        parts.append(marker(name, x, y, colour))

    return f"""<?xml version="1.0"?>
<!-- GENERATED by scripts/generate_world.py from config/campus_layout.yaml - do not edit by hand -->
<sdf version="1.9">
  <world name="south_campus">
    <physics name="default" type="ode">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
{spherical(origin)}
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.7 0.85 1.0 1</background>
      <shadows>false</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 30 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -0.9</direction>
    </light>

{ground(b, textured)}
{''.join(parts)}
  </world>
</sdf>
"""


def spherical(origin):
    """World origin on the globe (campus frame: x east, y north) for the navsat sensors."""
    if not origin:
        return ''
    return f"""
    <!-- world origin = campus frame origin (data/campus_frame.yaml), x east, y north;
         elevation unknown, 0 -->
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{origin['lat']}</latitude_deg>
      <longitude_deg>{origin['lon']}</longitude_deg>
      <elevation>0</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>
"""


def main():
    layout_path = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else PKG / 'config' / 'campus_layout.yaml'
    out_path = pathlib.Path(sys.argv[2]) if len(sys.argv) > 2 else PKG / 'worlds' / 'south_campus.sdf'
    layout = yaml.safe_load(layout_path.read_text())
    textured = (out_path.parent / GROUND_TEXTURE).is_file()
    out_path.write_text(generate(layout, textured))
    print(f'wrote {out_path}')


if __name__ == '__main__':
    main()
