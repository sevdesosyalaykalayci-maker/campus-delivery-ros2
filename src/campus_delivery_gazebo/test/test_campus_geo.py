"""Tests for the offline campus map tools (tools/campus_geo.py) and the committed map data."""
import math
import os
import sys

import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(PKG, 'tools'))
import campus_geo  # noqa: E402, I100  (tools/ is not a package)


def test_local_frame_round_trip_and_scale():
    f = campus_geo.LocalFrame(41.0835749, 29.0525287)
    assert f.to_xy(41.0835749, 29.0525287) == (0.0, 0.0)
    x, y = f.to_xy(41.0845749, 29.0535287)        # 0.001 deg north and east
    assert 110_900 < y * 1000 < 111_200            # metres per degree of latitude at 41 N
    assert 83_800 < x * 1000 < 84_200              # metres per degree of longitude at 41 N
    lat, lon = f.to_latlon(123.4, -56.7)
    assert f.to_xy(lat, lon) == pytest.approx((123.4, -56.7), abs=1e-6)


def test_min_area_rect_recovers_a_rotated_rectangle():
    corners = campus_geo.rect_corners(3.0, -2.0, 10.0, 4.0, math.radians(30))
    cx, cy, length, width, yaw = campus_geo.min_area_rect(corners)
    assert (cx, cy, length, width) == pytest.approx((3.0, -2.0, 10.0, 4.0), abs=1e-6)
    assert math.degrees(yaw) == pytest.approx(30.0, abs=1e-6)


def test_polygon_area_and_centroid():
    l_shape = [(0, 0), (4, 0), (4, 1), (1, 1), (1, 3), (0, 3)]
    assert campus_geo.polygon_area(l_shape) == pytest.approx(6.0)
    # a 4x1 bar centred at (2, 0.5) plus a 1x2 bar centred at (0.5, 2)
    assert campus_geo.polygon_centroid(l_shape) == pytest.approx(
        ((4 * 2 + 2 * 0.5) / 6, (4 * 0.5 + 2 * 2) / 6))
    _, _, length, width, _ = campus_geo.min_area_rect(l_shape)
    assert length * width > 6.0                    # an L does not fill its rectangle


def test_committed_frame_osm_and_georef_are_consistent():
    cfg = campus_geo.load_frame_config()
    s, w, n, e = cfg['osm_bbox']
    win = cfg['window']
    assert win['x_min'] < 0 < win['x_max'] and win['y_min'] < 0 < win['y_max']
    frame = campus_geo.load_frame()
    for x, y in ((win['x_min'], win['y_min']), (win['x_max'], win['y_max'])):
        lat, lon = frame.to_latlon(x, y)
        assert s < lat < n and w < lon < e         # the window lies in the downloaded area

    osm = campus_geo.load_osm()
    assert 'ODbL' in osm['osm3s']['copyright']
    feats = campus_geo.osm_features(osm, frame)
    names = {b['name'] for b in feats['buildings']}
    assert {'Albert Long Hall', 'Rektörlük Binası', 'Natuk Birkan Building'} <= names
    # the origin is the junction of the South Square footpaths
    at_origin = [h for h in feats['highways'] if h['kind'] == 'footway'
                 and any(math.hypot(x, y) < 0.05 for x, y in h['line'])]
    assert len(at_origin) >= 3

    with open(os.path.join(campus_geo.DATA_DIR, 'orienteering', 'georef.yaml'),
              encoding='utf-8') as f:
        georef = yaml.safe_load(f)
    assert 3900 < float(georef['map_scale'].split(':')[1]) < 4100
    assert georef['fit']['centroid_error_m']['median'] < 3.0
