import math

from campus_delivery_tasks.planning import (
    DROPOFF, Location, PICKUP, Planner, PlannerConfig, Request, RobotSpec)
import pytest

LOCS = {
    'depot': Location('depot', 0.0, 0.0),
    'a': Location('a', 20.0, 0.0),
    'b': Location('b', 22.0, 2.0),
    'c': Location('c', -20.0, 0.0),
    'garden': Location('garden', 10.0, 10.0, narrow_only=True),
}
HEAVY = RobotSpec('heavy', capacity_kg=50.0, speed_mps=0.8, fits_narrow=False,
                  start_location='depot')
AGILE = RobotSpec('agile', capacity_kg=8.0, speed_mps=1.2, fits_narrow=True,
                  start_location='depot')


def make(cfg=None):
    return Planner([HEAVY, AGILE], LOCS, config=cfg)


def assigned_to(plans, req_id):
    return [rid for rid, p in plans.items() if any(s.request_id == req_id for s in p.stops)]


def check_valid(planner, plans, requests):
    by_id = {r.request_id: r for r in requests}
    for rid, p in plans.items():
        assert planner.feasible(planner.robots[rid], p.stops, by_id)


def test_heavy_cargo_goes_to_heavy_robot():
    reqs = [Request('R1', 30.0, 'depot', 'a')]
    plans, rejected = make().plan(reqs)
    assert rejected == []
    assert assigned_to(plans, 'R1') == ['heavy']


def test_narrow_destination_goes_to_agile_robot():
    reqs = [Request('R1', 2.0, 'depot', 'garden')]
    plans, _ = make().plan(reqs)
    assert assigned_to(plans, 'R1') == ['agile']


def test_impossible_request_is_rejected():
    # too heavy for agile, but only agile fits the garden
    reqs = [Request('R1', 20.0, 'depot', 'garden'), Request('R2', 70.0, 'depot', 'a')]
    plans, rejected = make().plan(reqs)
    assert sorted(rejected) == ['R1', 'R2']
    assert all(not p.stops for p in plans.values())


def test_pickup_before_dropoff_and_capacity_respected():
    reqs = [Request(f'R{i}', 3.0, 'depot', d) for i, d in enumerate(['a', 'b', 'c', 'a', 'b'])]
    planner = make()
    plans, rejected = planner.plan(reqs)
    assert rejected == []
    check_valid(planner, plans, reqs)
    for p in plans.values():
        seen = set()
        for s in p.stops:
            if s.action == PICKUP:
                seen.add(s.request_id)
            else:
                assert s.action == DROPOFF and s.request_id in seen


def test_multiple_packages_in_one_trip():
    # two packages from the depot to nearby a and b: one robot should carry both at once
    reqs = [Request('R1', 10.0, 'depot', 'a'), Request('R2', 10.0, 'depot', 'b')]
    plans, _ = make(PlannerConfig(priority_weight=0.0)).plan(reqs)
    heavy = plans['heavy']
    actions = [s.action for s in heavy.stops]
    assert actions == [PICKUP, PICKUP, DROPOFF, DROPOFF]
    # depot -> a -> b is shorter than two separate round trips
    assert heavy.distance_m == pytest.approx(20.0 + math.hypot(2, 2))


def test_urgent_request_is_delivered_first():
    reqs = [Request('LOW', 2.0, 'depot', 'a', priority=1),
            Request('URGENT', 2.0, 'depot', 'c', priority=5)]
    # single robot to force an ordering decision
    planner = Planner([AGILE], LOCS, config=PlannerConfig(priority_weight=1.0))
    plans, _ = planner.plan(reqs)
    drops = [s.request_id for s in plans['agile'].stops if s.action == DROPOFF]
    assert drops[0] == 'URGENT'


def test_unknown_location_raises():
    with pytest.raises(ValueError):
        make().plan([Request('R1', 1.0, 'depot', 'nowhere')])
