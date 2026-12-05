import math

from campus_delivery_slam.grid_merge import (
    FREE, GridMerger, GridSpec, OCCUPIED, SourceMap, UNKNOWN)
import numpy as np

TARGET = GridSpec(resolution=1.0, width=10, height=10, origin_x=0.0, origin_y=0.0)


def src(values, pose, origin=(0.0, 0.0)):
    data = np.array(values, dtype=np.int8)
    spec = GridSpec(1.0, data.shape[1], data.shape[0], origin[0], origin[1])
    return SourceMap(spec, data, pose)


def test_empty_is_unknown():
    out = GridMerger(TARGET).merge([None, None])
    assert (out == UNKNOWN).all()


def test_translation():
    # 2x2 source map whose frame sits at (3, 4) in the global frame
    out = GridMerger(TARGET).merge([src([[0, 100], [0, 0]], (3.0, 4.0, 0.0))])
    assert out[4, 3] == FREE and out[4, 4] == OCCUPIED and out[5, 3] == FREE
    assert (out != UNKNOWN).sum() == 4


def test_rotation_90deg():
    # source frame at (5, 5) rotated +90 deg: source +x axis points to global +y
    out = GridMerger(TARGET).merge([src([[100, 0]], (5.0, 5.0, math.pi / 2))])
    assert out[5, 4] == OCCUPIED      # source cell (0, 0) covers global x in [4, 5], y in [5, 6]
    assert out[6, 4] == FREE          # source cell (0, 1) is one step further along global +y


def test_priority_occupied_over_free_over_unknown():
    a = src([[0, 0], [-1, -1]], (2.0, 2.0, 0.0))
    b = src([[100, -1], [0, -1]], (2.0, 2.0, 0.0))
    out = GridMerger(TARGET).merge([a, b])
    assert out[2, 2] == OCCUPIED     # free + occupied -> occupied
    assert out[2, 3] == FREE         # free + unknown -> free
    assert out[3, 2] == FREE         # unknown + free -> free
    assert out[3, 3] == UNKNOWN


def test_force_free_box_overrides_occupied():
    merger = GridMerger(TARGET)
    a = src([[100] * 6] * 6, (2.0, 2.0, 0.0))      # occupied block x, y in [2, 8]
    mask = np.zeros((TARGET.height, TARGET.width), dtype=bool)
    # 3.8 m x 1.2 m box at (5, 5) rotated 90 deg -> x in [4.4, 5.6], y in [3.1, 6.9]
    merger.mark_box(mask, 5.0, 5.0, math.pi / 2, 3.8, 1.2)
    out = merger.merge([a], force_free=mask)
    assert mask.sum() == 8                          # columns 4, 5 x rows 3..6
    assert mask[3:7, 4:6].all()
    assert (out[3:7, 4:6] == FREE).all()
    assert out[5, 3] == OCCUPIED and out[5, 6] == OCCUPIED and out[2, 4] == OCCUPIED
