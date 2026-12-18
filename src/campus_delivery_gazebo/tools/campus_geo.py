"""
Shared helpers for the offline campus map tools (Görev 1).

* The campus frame: x = east, y = north (ENU, REP-103) in metres around a fixed origin
  (``data/campus_frame.yaml``).  Over a few hundred metres a local tangent plane is exact
  to millimetres, so no map projection library is needed.
* OpenStreetMap data (``data/osm/south_campus.osm.json``, Overpass JSON with geometry)
  turned into polygons and lines in that frame.

The tools in this folder are not installed and not used at run time; they produce data and
documents that are committed (see docs/KAMPUS_PLANI.md).
"""
import json
import math
import os

import yaml

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.dirname(TOOLS_DIR)
DATA_DIR = os.path.join(PKG_DIR, 'data')
FRAME_FILE = os.path.join(DATA_DIR, 'campus_frame.yaml')
OSM_FILE = os.path.join(DATA_DIR, 'osm', 'south_campus.osm.json')

_WGS84_A = 6378137.0
_WGS84_E2 = 6.69437999014e-3


class LocalFrame:
    """Latitude/longitude <-> local east/north metres around (lat0, lon0)."""

    def __init__(self, lat0, lon0):
        self.lat0, self.lon0 = lat0, lon0
        phi = math.radians(lat0)
        w = math.sqrt(1.0 - _WGS84_E2 * math.sin(phi) ** 2)
        # metres per degree along the meridian and along the parallel at lat0
        self.m_per_deg_lat = math.radians(1.0) * _WGS84_A * (1.0 - _WGS84_E2) / w ** 3
        self.m_per_deg_lon = math.radians(1.0) * _WGS84_A * math.cos(phi) / w

    def to_xy(self, lat, lon):
        return ((lon - self.lon0) * self.m_per_deg_lon, (lat - self.lat0) * self.m_per_deg_lat)

    def to_latlon(self, x, y):
        return (self.lat0 + y / self.m_per_deg_lat, self.lon0 + x / self.m_per_deg_lon)


def load_frame_config(path=FRAME_FILE):
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def load_frame(path=FRAME_FILE):
    cfg = load_frame_config(path)
    return LocalFrame(cfg['origin']['lat'], cfg['origin']['lon'])


def load_osm(path=OSM_FILE):
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def polygon_area(poly):
    """Signed area (counter-clockwise > 0) of a ring given without the closing point."""
    return 0.5 * sum(x1 * y2 - x2 * y1
                     for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]))


def polygon_centroid(poly):
    a = polygon_area(poly)
    if abs(a) < 1e-9:
        return (sum(p[0] for p in poly) / len(poly), sum(p[1] for p in poly) / len(poly))
    cx = cy = 0.0
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        c = x1 * y2 - x2 * y1
        cx += (x1 + x2) * c
        cy += (y1 + y2) * c
    return (cx / (6.0 * a), cy / (6.0 * a))


def _convex_hull(points):
    pts = sorted(set(points))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def min_area_rect(poly):
    """
    Smallest rotated rectangle around a polygon (rotating calipers over the convex hull).

    Returns (cx, cy, length, width, yaw): length >= width, yaw = direction of the long side
    in (-pi/2, pi/2].
    """
    hull = _convex_hull([tuple(p) for p in poly])
    best = None
    for (x1, y1), (x2, y2) in zip(hull, hull[1:] + hull[:1]):
        ang = math.atan2(y2 - y1, x2 - x1)
        c, s = math.cos(ang), math.sin(ang)
        us = [x * c + y * s for x, y in hull]
        vs = [-x * s + y * c for x, y in hull]
        area = (max(us) - min(us)) * (max(vs) - min(vs))
        if best is None or area < best[0] - 1e-9:
            best = (area, ang, min(us), max(us), min(vs), max(vs))
    _, ang, u0, u1, v0, v1 = best
    c, s = math.cos(ang), math.sin(ang)
    um, vm = (u0 + u1) / 2.0, (v0 + v1) / 2.0
    cx, cy = um * c - vm * s, um * s + vm * c
    length, width = u1 - u0, v1 - v0
    if width > length:
        length, width, ang = width, length, ang + math.pi / 2.0
    while ang <= -math.pi / 2.0:
        ang += math.pi
    while ang > math.pi / 2.0:
        ang -= math.pi
    return cx, cy, length, width, ang


def rect_corners(cx, cy, length, width, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + du * c - dv * s, cy + du * s + dv * c)
            for du, dv in ((length / 2, width / 2), (-length / 2, width / 2),
                           (-length / 2, -width / 2), (length / 2, -width / 2))]


def osm_features(osm, frame):
    """
    Split Overpass elements into lists of dicts in the local frame.

    Keys: buildings (closed rings, `poly`), highways / barriers (`line`), areas (other closed
    ways with landuse/leisure/natural/amenity tags, `poly`), nodes (point features, `xy`).
    Each dict also has `id`, `tags` and `name`.
    """
    out = {'buildings': [], 'highways': [], 'barriers': [], 'areas': [], 'nodes': []}
    for e in osm['elements']:
        tags = e.get('tags', {})
        item = {'id': e['id'], 'tags': tags, 'name': tags.get('name', '')}
        if e['type'] == 'node':
            item['xy'] = frame.to_xy(e['lat'], e['lon'])
            out['nodes'].append(item)
            continue
        if e['type'] != 'way' or 'geometry' not in e:
            continue
        pts = [frame.to_xy(p['lat'], p['lon']) for p in e['geometry']]
        item['node_ids'] = e.get('nodes', [])
        closed = len(pts) > 3 and e.get('nodes', [0])[0] == e.get('nodes', [1])[-1]
        if 'building' in tags and closed:
            item['poly'] = pts[:-1]
            out['buildings'].append(item)
        elif 'highway' in tags:
            item['line'] = pts
            item['kind'] = tags['highway']
            out['highways'].append(item)
        elif 'barrier' in tags:
            item['line'] = pts
            out['barriers'].append(item)
        elif closed:
            item['poly'] = pts[:-1]
            out['areas'].append(item)
    return out
