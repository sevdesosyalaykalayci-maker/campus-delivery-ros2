"""Tests for map_metrics: reference grid geometry and the tolerant IoU."""
import math

from campus_delivery_slam.map_metrics import (
    _box, _read_pgm, compare, FREE, GridInfo, load_map, OCC, outline, plan_grid,
    reference_occupancy, reference_outline, save_map, UNKNOWN)
import numpy as np
import pytest

# one 4 m x 2 m building at (0, 0) inside a 20 m x 20 m walled area
LAYOUT = {'boundary': {'x_min': -10.0, 'x_max': 10.0, 'y_min': -10.0, 'y_max': 10.0},
          'buildings': {'b': [0.0, 0.0, 4.0, 2.0, 5.0]}}
INFO = GridInfo(0.05, (-12.0, -12.0), (480, 480))


def _perfect_map(shift_x=0.0):
    """Map a perfect SLAM would build (outline occupied, rest free), moved by shift_x."""
    ref = outline(reference_occupancy(LAYOUT, INFO))
    k = int(round(shift_x / INFO.resolution))
    grid = np.full(INFO.shape, FREE, np.int8)
    grid[np.roll(ref, k, axis=1)] = OCC
    return grid, ref


def test_cell_centres_convention():
    X, Y = INFO.cell_centres()
    assert X[0, 0] == pytest.approx(-11.975) and Y[0, 0] == pytest.approx(-11.975)
    assert X[0, 1] > X[0, 0] and Y[1, 0] > Y[0, 0]       # col -> +x, row -> +y


def test_building_area():
    # 4 x 2 m building = 8 m^2 = 3200 cells of 0.05 m (boundary walls excluded by region)
    occ = reference_occupancy(LAYOUT, INFO)
    X, Y = INFO.cell_centres()
    inner = (np.abs(X) < 5) & (np.abs(Y) < 5)
    assert np.count_nonzero(occ & inner) == pytest.approx(3200, rel=0.03)


def test_rotated_box():
    # a 2 x 0.5 box turned 90 deg covers (0, 0.9) but not (0.9, 0)
    X = np.array([[0.0, 0.9]])
    Y = np.array([[0.9, 0.0]])
    assert _box(X, Y, 0, 0, math.pi / 2, 2.0, 0.5).tolist() == [[True, False]]


def test_outline_is_one_cell_ring():
    filled = np.zeros((10, 10), bool)
    filled[2:8, 2:8] = True                               # 6 x 6 block
    assert np.count_nonzero(outline(filled)) == 6 * 6 - 4 * 4


def test_perfect_map_scores_one():
    grid, ref = _perfect_map()
    s = compare(grid, ref, INFO.resolution, tol=0.15)
    assert s.iou == pytest.approx(1.0) and s.mean_dist == pytest.approx(0.0)
    assert s.coverage == pytest.approx(1.0)


def test_small_shift_within_tolerance():
    grid, ref = _perfect_map(shift_x=0.10)                # 10 cm < 15 cm tolerance
    assert compare(grid, ref, INFO.resolution, tol=0.15).iou > 0.95
    assert compare(grid, ref, INFO.resolution, tol=0.0).iou < 0.5   # plain IoU collapses


def test_one_metre_shift_drops():
    grid, ref = _perfect_map(shift_x=1.0)
    s = compare(grid, ref, INFO.resolution, tol=0.15)
    assert s.iou < 0.5                                    # walls along y no longer match
    assert 0.3 < s.mean_dist < 1.0


def test_unseen_walls_are_not_misses():
    grid, ref = _perfect_map()
    X, _ = INFO.cell_centres()
    grid[X > 0] = UNKNOWN                                 # east half never observed
    s = compare(grid, ref, INFO.resolution, tol=0.15)
    assert s.iou == pytest.approx(1.0) and 0.4 < s.coverage < 0.6


def test_empty_map_is_nan():
    s = compare(np.full(INFO.shape, UNKNOWN, np.int8), _perfect_map()[1], 0.05)
    assert math.isnan(s.iou) and s.n_map == 0


def test_read_pgm(tmp_path):
    p = tmp_path / 'm.pgm'
    p.write_bytes(b'P5\n# comment\n3 2\n255\n' + bytes([0, 205, 254, 254, 205, 0]))
    assert _read_pgm(str(p)).tolist() == [[0, 205, 254], [254, 205, 0]]


def test_wall_just_outside_map_still_has_outline():
    # grid starts 0.1 m inside the south boundary wall's inner face (y = -9.85)
    info = GridInfo(0.05, (-5.0, -9.75), (100, 100))
    ref = reference_outline(LAYOUT, info)
    assert not ref[0].any()                               # wall itself is outside the grid
    full = reference_outline(LAYOUT, GridInfo(0.05, (-5.0, -10.5), (115, 100)))
    assert full[15:].tolist() == ref.tolist()             # same cells as on a bigger grid


def test_plan_map_round_trip(tmp_path):
    grid, info = plan_grid(LAYOUT)
    save_map(grid, info, str(tmp_path / 'plan'))
    loaded, linfo = load_map(str(tmp_path / 'plan.yaml'), pad=0.0)
    assert loaded.tolist() == grid.tolist()
    assert linfo.origin == pytest.approx(info.origin)
    # the plan map scores perfectly against its own reference
    s = compare(loaded, reference_outline(LAYOUT, linfo), linfo.resolution)
    assert s.iou == pytest.approx(1.0)
