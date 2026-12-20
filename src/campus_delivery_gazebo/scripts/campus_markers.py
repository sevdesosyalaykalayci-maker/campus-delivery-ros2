#!/usr/bin/env python3
"""
RViz markers of the campus for demos and videos (Görev 1): what the maps do not show.

Publishes, all in the "map" frame:

- /campus/markers (MarkerArray, latched, once): delivery places with their key and
  building, the loading bays (arrows in the robot's colour), the gates (garden gate,
  corridor gate, bollard rows; "only agile" if heavy does not fit) and the closable zones
  (closures.yaml).
- /campus/live_markers (MarkerArray, 4 Hz): a label above each robot (model, state from
  /fleet/robot_status, parcels on board and next stop from /<ns>/plan_execution) and the
  walking people (/pedestrians/poses).
- /campus/plan_markers (MarkerArray): each robot's latest delivery plan (/fleet/plans) as a
  numbered route through its stops.

    ros2 run campus_delivery_gazebo campus_markers.py
    (started by sim.launch.py; markers:=false to leave it out)

Texts are ASCII (RViz's font has no Turkish letters).
"""
import json
import math
import os
import re

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from geometry_msgs.msg import Point, PoseArray
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
import yaml

try:
    from campus_delivery_interfaces.msg import DeliveryPlan, PlanStop, RobotStatus
except ImportError:                     # the interfaces are not built: no plans / status
    DeliveryPlan = PlanStop = RobotStatus = None

ROBOTS = {'heavy': ('Husarion Panther', (1.0, 0.55, 0.1)),
          'agile': ('Clearpath Jackal', (0.2, 0.55, 1.0))}
HEAVY_WIDTH = 0.87             # heavy's Nav2 footprint (robots.yaml): narrower gates are agile's
STATES = ['IDLE', 'PLANNING', 'NAVIGATING', 'LOADING', 'UNLOADING', 'BLOCKED']
ASCII = str.maketrans('çğıöşüÇĞİÖŞÜâÂîÎ', 'cgiosuCGIOSUaAiI')
WHITE, YELLOW, ORANGE = (1.0, 1.0, 1.0), (1.0, 0.85, 0.1), (1.0, 0.45, 0.0)


def marker(ns, mid, mtype, frame='map', rgb=WHITE, a=1.0):
    m = Marker()
    m.header.frame_id = frame
    m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
    m.pose.orientation.w = 1.0
    m.color.r, m.color.g, m.color.b = rgb
    m.color.a = a
    return m


def text(ns, mid, x, y, z, txt, size, rgb=WHITE, frame='map'):
    m = marker(ns, mid, Marker.TEXT_VIEW_FACING, frame, rgb)
    m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
    m.scale.z = size
    m.text = txt.translate(ASCII)
    return m


def pt(x, y, z=0.05):
    return Point(x=float(x), y=float(y), z=float(z))


def narrow_passages(walls):
    """[(name, (x1, y1), (x2, y2), clear gap)] of walled-yard gates and bollard rows."""
    out = []
    for name, w1 in walls.items():                     # enclosure gate: <yard>_<side>1 / 2
        m = re.fullmatch(r'(.+_[pm][xy])1', name)
        if m and f'{m.group(1)}2' in walls:
            w2 = walls[f'{m.group(1)}2']
            a, b = w1[2:4], w2[0:2]
            out.append((m.group(1).rsplit('_', 1)[0], a, b, math.dist(a, b) - w1[4]))
    rows = {}
    for name, v in walls.items():
        if name.startswith('bollard_'):
            rows.setdefault(name.rsplit('_', 1)[0], []).append(v)
    for name, posts in rows.items():
        c = [((v[0] + v[2]) / 2, (v[1] + v[3]) / 2) for v in posts]
        gap = max(math.dist(p, q) for p, q in zip(c, c[1:])) - (
            posts[0][4] + math.dist(posts[0][:2], posts[0][2:4])) if len(c) > 1 else 0.0
        out.append((name, c[0], c[-1], gap))
    return out


class CampusMarkers(Node):

    def __init__(self):
        super().__init__('campus_markers')
        share = get_package_share_directory('campus_delivery_gazebo')
        self.declare_parameter('layout', os.path.join(share, 'config', 'campus_layout.yaml'))
        try:
            closures = os.path.join(get_package_share_directory('campus_delivery_navigation'),
                                    'config', 'closures.yaml')
        except PackageNotFoundError:
            closures = ''
        self.declare_parameter('closures', closures)
        with open(self.get_parameter('layout').value, encoding='utf-8') as f:
            self.layout = yaml.safe_load(f)
        path = self.get_parameter('closures').value
        self.zones = {}
        if path and os.path.isfile(path):
            with open(path, encoding='utf-8') as f:
                self.zones = yaml.safe_load(f).get('zones', {})

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.static_pub = self.create_publisher(MarkerArray, '/campus/markers', latched)
        self.live_pub = self.create_publisher(MarkerArray, '/campus/live_markers', 10)
        self.plan_pub = self.create_publisher(MarkerArray, '/campus/plan_markers', latched)
        self.status, self.peds, self.plans, self.execution = {}, [], {}, {}
        self.create_subscription(PoseArray, '/pedestrians/poses', self._on_peds, 10)
        for robot in ROBOTS:
            self.create_subscription(String, f'/{robot}/plan_execution',
                                     lambda msg, r=robot: self._on_execution(r, msg), 10)
        if RobotStatus is not None:
            self.create_subscription(RobotStatus, '/fleet/robot_status', self._on_status, 10)
            self.create_subscription(DeliveryPlan, '/fleet/plans', self._on_plan, 10)
        self.static_pub.publish(self.static_markers())
        self.create_timer(0.25, self._publish_live)
        self.get_logger().info('campus markers: /campus/markers, /campus/live_markers, '
                               '/campus/plan_markers')

    # ---- static: places, bays, narrow passages, closable zones ------------------------
    def static_markers(self):
        arr, i = MarkerArray(), 0
        for name, loc in self.layout['locations'].items():
            x, y, _ = loc['pose']
            depot, narrow = name == 'distribution_center', loc.get('narrow_only', False)
            rgb = (0.9, 0.2, 0.2) if depot else (0.3, 0.6, 1.0) if narrow else (0.2, 0.85, 0.3)
            disc = marker('places', i, Marker.CYLINDER, rgb=rgb, a=0.7)
            disc.pose.position.x, disc.pose.position.y, disc.pose.position.z = x, y, 0.03
            disc.scale.x = disc.scale.y = 1.2
            disc.scale.z = 0.06
            label = f'{name}\n{loc.get("building", "")}'
            if narrow:
                label += '\n(only agile)'
            arr.markers += [disc, text('place_names', i, x, y, 2.5, label, 1.4, WHITE)]
            for robot, (bx, by, byaw) in (loc.get('bays') or {}).items():
                a = marker('bays', len(arr.markers), Marker.ARROW, rgb=ROBOTS[robot][1])
                a.points = [pt(bx, by, 0.1), pt(bx + 1.2 * math.cos(byaw),
                                                by + 1.2 * math.sin(byaw), 0.1)]
                a.scale.x, a.scale.y, a.scale.z = 0.15, 0.35, 0.35
                arr.markers.append(a)
            i += 1
        for k, (name, a, b, gap) in enumerate(narrow_passages(self.layout['walls'])):
            line = marker('narrow_passages', k, Marker.LINE_LIST, rgb=YELLOW)
            line.points = [pt(*a, 0.1), pt(*b, 0.1)]
            line.scale.x = 0.25
            mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
            label = f'narrow passage {gap:.2f} m\n(only agile)' if gap < HEAVY_WIDTH \
                else f'gate {gap:.2f} m'
            arr.markers += [line, text('narrow_names', k, mx, my, 1.6, label, 1.0, YELLOW)]
        for k, (zid, z) in enumerate(self.zones.items()):
            poly = z['polygon']
            line = marker('closable_zones', k, Marker.LINE_STRIP, rgb=ORANGE, a=0.9)
            line.points = [pt(px, py, 0.08) for px, py in poly + poly[:1]]
            line.scale.x = 0.15
            cx = sum(p[0] for p in poly) / len(poly)
            cy = sum(p[1] for p in poly) / len(poly)
            arr.markers += [line, text('closable_names', k, cx, cy, 0.8,
                                       f'closable: {zid}', 0.7, ORANGE)]
        return arr

    # ---- live: robot labels and pedestrians -------------------------------------------
    def _on_status(self, msg):
        self.status[msg.robot_id] = msg

    def _on_execution(self, robot, msg):
        try:
            self.execution[robot] = json.loads(msg.data)
        except ValueError:
            pass

    def _on_peds(self, msg):
        self.peds = [(p.position.x, p.position.y) for p in msg.poses]

    def robot_label(self, robot, model):
        """Model; state; parcels on board and the next stop (plan_execution contract)."""
        label = f'{robot} ({model})'
        s = self.status.get(robot)
        if s is not None:
            label += f'\n{STATES[s.state] if s.state < len(STATES) else s.state}'
            if s.capacity_kg > 0:
                label += f'  {s.current_load_kg:.0f}/{s.capacity_kg:.0f} kg'
        ex = self.execution.get(robot)
        if ex and ex.get('stops'):
            stops, cur = ex['stops'], ex.get('current_stop')
            done = stops if cur is None else stops[:cur]
            missed = set(ex.get('missed_stops') or [])
            on_board = sum(1 if st.startswith('P:') else -1
                           for i, st in enumerate(done) if i not in missed)
            label += f'\nparcels on board: {max(on_board, 0)}'
            if cur is not None and cur < len(stops):
                kind, rest = stops[cur].split(':', 1)
                req, loc = rest.split('@', 1)
                label += f'\n-> {"pick up" if kind == "P" else "drop"} {req} at {loc}'
            else:
                label += f'\nplan {ex.get("state", "")}'
        return label

    def _publish_live(self):
        arr = MarkerArray()
        for k, (robot, (model, rgb)) in enumerate(ROBOTS.items()):
            label = self.robot_label(robot, model)
            m = text('robot_labels', k, 0.0, 0.0, 1.3, label, 0.55, rgb,
                     frame=f'{robot}/base_footprint')
            m.frame_locked = True
            arr.markers.append(m)
        for k, (x, y) in enumerate(self.peds):
            body = marker('pedestrians', 2 * k, Marker.CYLINDER, rgb=(0.85, 0.3, 0.6))
            body.pose.position.x, body.pose.position.y, body.pose.position.z = x, y, 0.65
            body.scale.x = body.scale.y = 0.45
            body.scale.z = 1.3
            head = marker('pedestrians', 2 * k + 1, Marker.SPHERE, rgb=(0.95, 0.8, 0.65))
            head.pose.position.x, head.pose.position.y, head.pose.position.z = x, y, 1.5
            head.scale.x = head.scale.y = head.scale.z = 0.3
            for m in (body, head):
                m.lifetime.nanosec = 600_000_000
            arr.markers += [body, head]
        self.live_pub.publish(arr)

    # ---- plans: numbered route per robot ----------------------------------------------
    def _on_plan(self, msg):
        """Keep each robot's latest plan; republish all of them (the topic is latched)."""
        robot = msg.robot_id
        rgb = ROBOTS.get(robot, ('', (0.8, 0.8, 0.8)))[1]
        arr = MarkerArray()
        pts = []
        for n, stop in enumerate(msg.stops):
            loc = self.layout['locations'].get(stop.location)
            if loc is None:
                continue
            x, y, _ = (loc.get('bays') or {}).get(robot, loc['pose'])
            pts.append(pt(x, y, 0.3))
            actions = {PlanStop.PICKUP: 'pick up', PlanStop.DROPOFF: 'drop'}
            act = actions.get(stop.action, 'transfer')
            dy = 0.8 if robot == 'heavy' else -0.8          # the two robots' labels apart
            arr.markers.append(text(f'plan_{robot}', n + 1, x, y + dy, 1.0,
                                    f'{robot} {n + 1}: {act} {stop.request_id}', 0.6, rgb))
        if len(pts) > 1:
            line = marker(f'plan_{robot}', 1000, Marker.LINE_STRIP, rgb=rgb, a=0.8)
            line.points = pts
            line.scale.x = 0.3
            arr.markers.append(line)
        self.plans[robot] = arr.markers
        clear = marker('plans', 0, Marker.LINE_STRIP)
        clear.action = Marker.DELETEALL
        out = MarkerArray(markers=[clear])
        for markers in self.plans.values():
            out.markers += markers
        self.plan_pub.publish(out)


def main():
    rclpy.init()
    node = CampusMarkers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):     # Ctrl-C / launch shutdown
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
