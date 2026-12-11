"""robot_specs reads the sizes from robots.yaml (the source file in this repository)."""
import os

from campus_delivery_slam import robot_specs
import pytest

ROBOTS_YAML = os.path.join(os.path.dirname(__file__), '..', '..', 'campus_delivery_navigation',
                           'config', 'robots.yaml')


def test_body_is_the_real_size():
    assert robot_specs.body('heavy', ROBOTS_YAML) == (1.00, 0.75)
    assert robot_specs.body('agile', ROBOTS_YAML) == (0.42, 0.32)


def test_scan_filter_box_is_body_plus_margin():
    # these were the hard-coded values in slam.launch.py / localization.launch.py
    assert robot_specs.scan_filter_box('heavy', ROBOTS_YAML) == (1.2, 0.95)
    assert robot_specs.scan_filter_box('agile', ROBOTS_YAML) == (0.62, 0.52)


def test_footprint_half_width_matches_nav2():
    assert robot_specs.footprint_half_width('heavy', ROBOTS_YAML) == pytest.approx(0.405)
    assert robot_specs.footprint_half_width('agile', ROBOTS_YAML) == pytest.approx(0.19)
