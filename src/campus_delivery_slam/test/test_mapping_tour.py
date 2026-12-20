# Copyright 2026 campus_delivery contributors
# Licensed under the Apache License, Version 2.0
"""Tests for the mapping tour's retry/skip rule and the drive back home."""
import math

from campus_delivery_slam.mapping_tour import after_failure, tour_poses, with_home


def test_retries_then_skips():
    # waypoint 4 fails: 3 retries on the same waypoint, then it is skipped
    start, r = 4, 0
    seen = []
    for _ in range(4):
        start, r, skipped = after_failure(4, r, 3)
        seen.append((start, skipped))
    assert seen == [(4, False), (4, False), (4, False), (5, True)]
    assert r == 0                       # the next waypoint gets its own retries


def test_zero_retries_skips_at_once():
    assert after_failure(2, 0, 0) == (3, 0, True)


def test_home_appended_and_heading():
    pts = with_home([[0.0, 0.0], [10.0, 0.0]], (10.0, 10.0))
    assert pts[-1] == [10.0, 10.0]
    poses = tour_poses(pts)
    # the last tour point now heads to home (+y), not along the old last leg
    assert math.isclose(poses[1][2], math.pi / 2)


def test_no_home():
    assert with_home([[1, 2]], None) == [[1, 2]]
