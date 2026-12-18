"""robot_specs reads the sizes from robots.yaml (the source file in this repository)."""
import os

from campus_delivery_slam import robot_specs
import pytest

ROBOTS_YAML = os.path.join(os.path.dirname(__file__), '..', '..', 'campus_delivery_navigation',
                           'config', 'robots.yaml')


def test_body_is_the_real_size():
    # Husarion Panther and Clearpath Jackal bodies (Görev 1, 2026-12-18)
    assert robot_specs.body('heavy', ROBOTS_YAML) == (0.81, 0.85)
    assert robot_specs.body('agile', ROBOTS_YAML) == (0.51, 0.43)


def test_scan_filter_box_is_body_plus_margin():
    # body + 0.10 m per side (the box robots' values were (1.2, 0.95) / (0.62, 0.52))
    assert robot_specs.scan_filter_box('heavy', ROBOTS_YAML) == (1.01, 1.05)
    assert robot_specs.scan_filter_box('agile', ROBOTS_YAML) == (0.71, 0.63)


def test_footprint_half_width_matches_nav2():
    assert robot_specs.footprint_half_width('heavy', ROBOTS_YAML) == pytest.approx(0.435)
    # agile: Jackal body + 1 cm per side since 2026-12-18 (Görev 3, gorev3_kararlar K15)
    assert robot_specs.footprint_half_width('agile', ROBOTS_YAML) == pytest.approx(0.225)
