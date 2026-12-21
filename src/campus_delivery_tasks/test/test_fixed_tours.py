"""Fixed tours ("3 tours" scenario): parsing, checks against the campus layout, summary."""
import os

from campus_delivery_tasks.fixed_tours import (describe_fixed, load_fixed_tours,
                                               timeline_table)
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))


def _load(name):
    with open(name) as f:
        return yaml.safe_load(f)


def _layout():
    return _load(os.path.join(HERE, '..', '..', 'campus_delivery_gazebo', 'config',
                              'campus_layout.yaml'))


def _mission():
    return _load(os.path.join(HERE, '..', 'config', 'mobile_depot_3tur.yaml'))


def test_3tur_mission_matches_the_plan():
    """KAMPUS_PLANI §6.8: three tours, heavy's stop and agile's two stops in this order."""
    m = load_fixed_tours(_mission(), _layout())
    assert m.station == 'station'
    assert [t.location for t in m.tours] == ['dining_hall', 'student_center', 'library']
    assert [[d.location for d in t.carrier] for t in m.tours] == [
        ['square', 'square_north'], ['parking_lot', 'library_back'],
        ['cafe_front', 'garden_cafe']]
    assert all(t.depot_kg == 25 and t.carrier_kg == [5, 5] for t in m.tours)
    assert m.depot_return and m.carrier_return
    assert 'tour 3: depot H3@library' in describe_fixed(m)


def test_station_has_bays_for_both_robots():
    bays = _layout()['locations']['station']['bays']
    assert set(bays) >= {'heavy', 'agile'}


def test_no_fixed_tours_section():
    assert load_fixed_tours({'depot_schedule': []}) is None


def test_checks_reject_bad_missions():
    layout = _layout()
    narrow = {'fixed_tours': {'tours': [{'depot': 'garden_cafe', 'carrier': ['square']}]}}
    with pytest.raises(ValueError, match='narrow_only'):
        load_fixed_tours(narrow, layout)
    unknown = {'fixed_tours': {'tours': [{'depot': 'library', 'carrier': ['nowhere']}]}}
    with pytest.raises(ValueError, match='unknown place'):
        load_fixed_tours(unknown, layout)
    dup = {'fixed_tours': {'tours': [
        {'depot': {'id': 'X', 'location': 'library'}, 'carrier': [{'id': 'X',
                                                                   'location': 'square'}]}]}}
    with pytest.raises(ValueError, match='twice'):
        load_fixed_tours(dup, layout)
    with pytest.raises(ValueError, match='no tours'):
        load_fixed_tours({'fixed_tours': {'tours': []}}, layout)


def test_default_ids_and_plain_names():
    m = load_fixed_tours({'fixed_tours': {'tours': [
        {'depot': 'library', 'carrier': ['square', 'cafe_front']}]}}, _layout())
    t = m.tours[0]
    assert t.depot_parcel.delivery_id == 'H1'
    assert [d.delivery_id for d in t.carrier] == ['L1a', 'L1b']


def test_timeline_table():
    rows = timeline_table([
        {'depot_parked': 100.0, 'carrier_arrived': 90.0, 'loaded': 130.0, 'carrier_done': 300.0},
        {'depot_parked': 400.0, 'carrier_arrived': 450.0, 'loaded': 470.0},
    ]).splitlines()
    assert rows[2] == '| 1 | 1:40 | 30 s | 10 s | 5:00 |'
    assert rows[3] == '| 2 | 7:30 | 70 s | 0 s | - |'
