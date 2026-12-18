#!/usr/bin/env python3
"""
Generate worlds/south_campus.sdf from config/campus_layout.yaml.

Usage (from the package directory):
    python3 scripts/generate_world.py [layout.yaml] [out.sdf]

The world's <spherical_coordinates> (for the robots' GNSS) come from the campus frame origin
in data/campus_frame.yaml.  Buildings may carry a yaw as 6th value.  Walls named hedge_* (edges
of non-drivable ground)
and steps_* (stairs) are grouped into one model each.  If worlds/textures/south_campus_ground.jpg
exists (tools/ground_texture.py), it is stretched over the boundary as the ground.
"""
import math
import pathlib
import sys

import yaml

PKG = pathlib.Path(__file__).resolve().parent.parent
GROUND_TEXTURE = 'textures/south_campus_ground.jpg'      # relative to the world file
WALL_GROUPS = {'hedge_': ('hedges', '0.18 0.38 0.14 1'),
               'steps_': ('steps', '0.62 0.6 0.55 1')}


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


def tree(name, x, y):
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
        <visual name="crown"><pose>0 0 3.8 0 0 0</pose>
          <geometry><sphere><radius>1.6</radius></sphere></geometry>
          <material><ambient>0.1 0.5 0.15 1</ambient><diffuse>0.1 0.5 0.15 1</diffuse></material></visual>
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
    for name, (x1, y1, x2, y2, th, sz) in layout.get('walls', {}).items():
        length = math.hypot(x2 - x1, y2 - y1)
        yaw = math.atan2(y2 - y1, x2 - x1)
        geom = ((x1 + x2) / 2, (y1 + y2) / 2, sz / 2, yaw, length + th, th, sz)
        prefix = next((p for p in WALL_GROUPS if name.startswith(p)), None)
        if prefix:
            groups[prefix].append(geom)
        else:
            parts.append(box(name, *geom, '0.6 0.6 0.55 1'))
    for prefix, boxes in groups.items():
        if boxes:
            parts.append(box_group(WALL_GROUPS[prefix][0], boxes, WALL_GROUPS[prefix][1]))
    for i, (x, y) in enumerate(layout.get('trees', [])):
        parts.append(tree(f'tree_{i}', x, y))
    for i, (x, y, yaw) in enumerate(layout.get('benches', [])):
        # seat + backrest modelled as one 0.8 m block so that both LiDARs (0.26 m / 0.68 m) see it
        parts.append(box(f'bench_{i}', x, y, 0.4, yaw, 1.6, 0.5, 0.8, '0.45 0.3 0.15 1'))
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
