import os

from campus_delivery_navigation.scenario_runner import load_events
import pytest

DEMO = os.path.join(os.path.dirname(__file__), '..', 'config', 'scenarios', 'demo.yaml')


def test_demo_scenario_is_valid_and_sorted():
    events = load_events(DEMO)
    assert [e['t'] for e in events] == sorted(e['t'] for e in events)
    rows = [r for e in events if 'submit' in e for r in e['submit']]
    assert rows and all(len(r) == 5 for r in rows)


def test_bad_event_is_rejected(tmp_path):
    f = tmp_path / 's.yaml'
    f.write_text('events:\n  - {t: 1, close: a, open: b}\n')
    with pytest.raises(ValueError):
        load_events(str(f))


def test_depot_scenario_needs_no_fleet_manager():
    from campus_delivery_navigation.scenario_runner import needs_fleet
    depot = os.path.join(os.path.dirname(__file__), '..', 'config', 'scenarios', 'depot.yaml')
    assert not needs_fleet(load_events(depot))
    assert needs_fleet(load_events(DEMO))
