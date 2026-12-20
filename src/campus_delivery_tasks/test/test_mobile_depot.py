import itertools
import math

from campus_delivery_tasks.mobile_depot import (
    CarrierConfig, clear_of_buildings, Delivery, DepotStop, load_config, matrix_distance,
    MobileDepotPlanner, parse_time, side_pose)
from campus_delivery_tasks.planning import euclidean, Location
import pytest

# a 100 m wide toy campus: depot starts west, ends east; deliveries in both halves
LOCS = {n: Location(n, x, y) for n, x, y in [
    ('west', -50.0, 0.0), ('mid', 0.0, 0.0), ('east', 50.0, 0.0),
    ('w1', -45.0, 10.0), ('w2', -45.0, -10.0), ('w3', -40.0, 15.0),
    ('e1', 45.0, 10.0), ('e2', 45.0, -10.0), ('e3', 40.0, 15.0),
    ('m1', 0.0, 20.0),
]}
DIST = euclidean(LOCS)


def carrier(**kw):
    base = {'capacity': 3, 'speed_mps': 1.0, 'start_location': 'west', 'load_time_s': 10.0,
            'unload_time_s': 5.0, 'time_limit_s': 1.0}
    base.update(kw)
    return CarrierConfig(**base)


def deliveries(names):
    return [Delivery(f'D{i}', n) for i, n in enumerate(names)]


def all_delivered(plan, ds):
    got = sorted(d.delivery_id for t in plan.tours for d in t.deliveries)
    return got == sorted(d.delivery_id for d in ds)


def test_capacity_and_coverage():
    sched = [DepotStop('west', 0.0, 300.0), DepotStop('east', 500.0)]
    ds = deliveries(['w1', 'w2', 'w3', 'e1', 'e2', 'e3', 'm1'])
    plan = MobileDepotPlanner(sched, carrier(), DIST, LOCS).plan(ds)
    assert plan.feasible and not plan.rejected
    assert all_delivered(plan, ds)
    for t in plan.tours:
        assert len(t.deliveries) <= 3
        stop = sched[t.depot_stop]
        # loading happens while the depot is parked there
        assert t.load_start_s >= stop.arrive_s - 1e-9
        assert t.depart_s <= stop.depart_s + 1e-9
        assert t.load_start_s >= t.arrive_s


def test_waits_for_late_depot():
    sched = [DepotStop('west', 100.0)]
    plan = MobileDepotPlanner(sched, carrier(), DIST, LOCS).plan(deliveries(['w1']))
    t = plan.tours[0]
    assert t.arrive_s == pytest.approx(0.0)
    assert t.load_start_s == pytest.approx(100.0)
    assert t.wait_s == pytest.approx(100.0)
    assert plan.finish_s == pytest.approx(110.0 + math.hypot(5, 10) + 5.0)


def test_reloads_where_the_depot_will_be():
    # the depot leaves the west before tour 1 is back, so tour 2 loads in the east
    sched = [DepotStop('west', 0.0, 60.0), DepotStop('east', 200.0)]
    plan = MobileDepotPlanner(sched, carrier(), DIST, LOCS).plan(
        deliveries(['w1', 'w2', 'w3', 'e1', 'e2', 'e3']))
    assert [t.depot_location for t in plan.tours] == ['west', 'east']
    assert {d.location for d in plan.tours[0].deliveries} == {'w1', 'w2', 'w3'}
    assert {d.location for d in plan.tours[1].deliveries} == {'e1', 'e2', 'e3'}


def test_missed_window_uses_next_stop():
    # depot leaves west at t=20; carrier starts in the east and cannot make it
    sched = [DepotStop('west', 0.0, 20.0), DepotStop('mid', 200.0)]
    plan = MobileDepotPlanner(sched, carrier(start_location='east'), DIST, LOCS).plan(
        deliveries(['e1']))
    assert plan.tours[0].depot_location == 'mid'
    assert plan.tours[0].load_start_s == pytest.approx(200.0)


def test_unreachable_depot_rejects_everything():
    sched = [DepotStop('west', 0.0, 5.0)]
    plan = MobileDepotPlanner(sched, carrier(start_location='east'), DIST, LOCS).plan(
        deliveries(['e1', 'e2']))
    assert not plan.feasible
    assert sorted(plan.rejected) == ['D0', 'D1']


def test_too_big_delivery_rejected():
    sched = [DepotStop('west', 0.0)]
    ds = [Delivery('BIG', 'w1', parcels=4), Delivery('OK', 'w2', parcels=3)]
    plan = MobileDepotPlanner(sched, carrier(), DIST, LOCS).plan(ds)
    assert plan.rejected == ['BIG']
    assert [d.delivery_id for t in plan.tours for d in t.deliveries] == ['OK']


def test_return_to_depot():
    sched = [DepotStop('west', 0.0, 100.0), DepotStop('mid', 150.0)]
    plan = MobileDepotPlanner(sched, carrier(return_to_depot=True), DIST, LOCS).plan(
        deliveries(['w1']))
    assert plan.final_depot_stop is not None
    assert plan.finish_s > plan.tours[-1].end_s


def test_unknown_location():
    with pytest.raises(ValueError):
        MobileDepotPlanner([DepotStop('west', 0.0)], carrier(), DIST, LOCS).plan(
            deliveries(['nowhere']))


def test_bad_schedule():
    with pytest.raises(ValueError):
        MobileDepotPlanner([DepotStop('west', 0.0, 100.0), DepotStop('east', 50.0)],
                           carrier(), DIST, LOCS)


def test_held_karp_matches_brute_force():
    p = MobileDepotPlanner([DepotStop('west', 0.0)], carrier(), DIST, LOCS)
    locs = ('w1', 'e2', 'm1', 'e3', 'w3', 'e1')
    paths = p._best_paths('mid', locs)
    for end, (_, d, order) in paths.items():
        best = math.inf
        for perm in itertools.permutations(range(len(locs))):
            if perm[-1] != end:
                continue
            pos, dd = 'mid', 0.0
            for k in perm:
                dd += DIST(pos, locs[k])
                pos = locs[k]
            best = min(best, dd)
        assert d == pytest.approx(best)
        assert order[-1] == end and sorted(order) == list(range(len(locs)))


def _brute_force(planner, ds, cap):
    """Best objective over every ordered split of every permutation into tours <= cap."""
    best = math.inf
    n = len(ds)
    for perm in itertools.permutations(ds):
        for cuts in itertools.product([0, 1], repeat=n - 1):
            tours, cur = [], [perm[0]]
            for d, c in zip(perm[1:], cuts):
                if c:
                    tours.append(cur)
                    cur = []
                cur.append(d)
            tours.append(cur)
            if any(len(t) > cap for t in tours):
                continue
            best = min(best, planner.evaluate(tours)[0])
    return best


@pytest.mark.parametrize('names', [
    ['w1', 'e1', 'm1', 'e2', 'w2'],
    ['e1', 'e2', 'e3', 'w1', 'm1'],
])
def test_near_optimal_vs_brute_force(names):
    sched = [DepotStop('west', 0.0, 120.0), DepotStop('mid', 160.0, 400.0),
             DepotStop('east', 450.0)]
    cfg = carrier(capacity=2)
    planner = MobileDepotPlanner(sched, cfg, DIST, LOCS)
    ds = deliveries(names)
    plan = planner.plan(ds)
    obj = plan.finish_s + cfg.distance_weight * plan.distance_m
    best = _brute_force(planner, ds, 2)
    assert all_delivered(plan, ds)
    assert obj <= best * 1.05 + 1e-6


def test_matrix_distance():
    m = {'a': {'b': 12.0}, 'b': {'c': -1}}
    d = matrix_distance(m, fallback=lambda a, b: 99.0)
    assert d('a', 'b') == 12.0 and d('b', 'a') == 12.0
    assert d('c', 'b') == math.inf
    assert d('a', 'c') == 99.0
    assert d('a', 'a') == 0.0


def test_parse_time_and_config():
    assert parse_time(90) == 90.0
    assert parse_time('2m') == 120.0
    assert parse_time('1:30') == 90.0
    assert parse_time('1:00:00') == 3600.0
    assert parse_time(None) == math.inf
    sched, ds, car = load_config({
        'depot_schedule': [{'location': 'west', 'arrive': 0, 'depart': '5m'},
                           {'location': 'east', 'arrive': '8m'}],
        'deliveries': ['w1', {'id': 'X', 'location': 'e1', 'parcels': 2}],
        'carrier': {'capacity': 4},
    })
    assert sched[0].depart_s == 300.0 and sched[1].depart_s == math.inf
    assert [d.delivery_id for d in ds] == ['D1', 'X'] and ds[1].parcels == 2
    assert car == {'capacity': 4}


def test_large_capacity_uses_heuristic_path():
    pts = {f'q{i}': Location(f'q{i}', float(i), 0.0) for i in range(12)}
    pts['dep'] = Location('dep', -1.0, 0.0)
    cfg = CarrierConfig(capacity=12, speed_mps=1.0, start_location='dep', load_time_s=0.0,
                        unload_time_s=0.0, time_limit_s=0.5)
    planner = MobileDepotPlanner([DepotStop('dep', 0.0)], cfg, euclidean(pts), pts)
    plan = planner.plan([Delivery(f'D{i}', f'q{11 - i}') for i in range(12)])
    assert len(plan.tours) == 1
    assert plan.finish_s == pytest.approx(12.0)      # straight line along the row


def test_shipped_mission_is_feasible():
    import os
    import yaml
    from campus_delivery_tasks.mobile_depot import build_planner
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, '..', 'config', 'mobile_depot.yaml')) as f:
        mission = yaml.safe_load(f)
    with open(os.path.join(here, '..', '..', 'campus_delivery_gazebo', 'config',
                           'campus_layout.yaml')) as f:
        layout = yaml.safe_load(f)
    planner, ds = build_planner(mission, layout, time_limit_s=0.5)
    plan = planner.plan(ds)
    assert plan.feasible and not plan.rejected
    assert all_delivered(plan, ds)
    for t in plan.tours:
        assert sum(d.parcels for d in t.deliveries) <= planner.cfg.capacity


def test_narrow_only_depot_stop_rejected():
    from campus_delivery_tasks.mobile_depot import build_planner
    layout = {'locations': {'a': {'pose': [0, 0, 0]},
                            'n': {'pose': [5, 0, 0], 'narrow_only': True}}}
    mission = {'depot_schedule': [{'location': 'n', 'arrive': 0}], 'deliveries': ['a']}
    with pytest.raises(ValueError):
        build_planner(mission, layout)


def test_side_poses():
    x, y, yaw = side_pose([-10.0, -10.5, math.pi / 2], 2.5)
    assert (x, y) == (pytest.approx(-12.5), pytest.approx(-10.5))
    assert yaw == pytest.approx(math.pi / 2)
    x, y, _ = side_pose([0.0, 0.0, 0.0], 2.0)
    assert (x, y) == (pytest.approx(0.0), pytest.approx(2.0))
    sched, _, _ = load_config({'depot_schedule': [
        {'location': 'a', 'arrive': 0, 'loading_pose': [1, 2, 0], 'depot_pose': [3, 4, 0]},
        {'location': 'b', 'arrive': 9}], 'deliveries': []})
    assert sched[0].loading_pose == (1.0, 2.0, 0.0) and sched[0].depot_pose == (3.0, 4.0, 0.0)
    assert sched[1].loading_pose is None and sched[1].depot_pose is None


def test_clear_of_buildings():
    bld = {'student_center': [0.0, -30.0, 18.0, 8.0, 6.0]}       # y from -34 to -26
    assert clear_of_buildings([2.5, -24.5, -1.57], bld, 2.5) == (2.5, -23.5, -1.57)
    assert clear_of_buildings([2.5, -20.0, 0.0], bld, 2.5) == (2.5, -20.0, 0.0)
    x, y, _ = clear_of_buildings([10.0, -30.0, 0.0], bld, 2.5)  # east side
    assert (x, y) == (11.5, -30.0)


def test_parcel_generator_is_seeded():
    from campus_delivery_tasks.mobile_depot import ParcelGenerator
    a = ParcelGenerator(['w1', 'e1', 'm1'], seed=3).make(6)
    b = ParcelGenerator(['w1', 'e1', 'm1'], seed=3).make(6)
    assert a == b
    assert [d.delivery_id for d in a] == [f'P{i}' for i in range(1, 7)]
    assert {d.location for d in a} <= {'w1', 'e1', 'm1'}


def test_replan_from_loading_stop():
    from campus_delivery_tasks.mobile_depot import replan_from
    sched = [DepotStop('west', 0.0, 300.0), DepotStop('east', 400.0)]
    planner = MobileDepotPlanner(sched, carrier(), DIST, LOCS)
    pending = deliveries(['w1', 'w2', 'e1', 'e2', 'e3'])
    plan = replan_from(planner, pending, 'west', 100.0, loading_at=0)
    assert all_delivered(plan, pending)
    assert plan.tours[0].depot_stop == 0
    assert plan.tours[0].load_start_s == pytest.approx(100.0)
    # the west stop is closed by now: everything is loaded in the east
    late = replan_from(planner, pending, 'mid', 350.0)
    assert {t.depot_stop for t in late.tours} == {1}
    assert late.tours[0].load_start_s >= 400.0


def test_reload_at_last_stop_keeps_the_stop():
    """A reload at the final (open-ended) stop must still allow more than one tour there."""
    from campus_delivery_tasks.mobile_depot import replan_from
    sched = [DepotStop('west', 0.0, 300.0), DepotStop('east', 400.0)]
    planner = MobileDepotPlanner(sched, carrier(), DIST, LOCS)
    pending = deliveries(['e1', 'e2', 'e3', 'm1', 'w1', 'w2', 'w3'])
    plan = replan_from(planner, pending, 'east', 500.0, loading_at=1)
    assert plan.rejected == []
    assert all_delivered(plan, pending)
    assert plan.tours[0].load_start_s == pytest.approx(500.0)
    assert {t.depot_stop for t in plan.tours} == {1}
    # same for a stop that is still open for a while: come back for a second load
    plan = replan_from(planner, pending, 'west', 50.0, loading_at=0)
    assert all_delivered(plan, pending)
    assert [t.depot_stop for t in plan.tours].count(0) >= 2


def test_dynamic_loop_delivers_everything():
    """Offline version of the node's dynamic mode: parcels arrive, replan at each reload."""
    import os
    import yaml
    from campus_delivery_tasks.mobile_depot import (build_planner, delivery_candidates,
                                                    ParcelGenerator, replan_from)
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, '..', 'config', 'mobile_depot_dynamic.yaml')) as f:
        mission = yaml.safe_load(f)
    with open(os.path.join(here, '..', '..', 'campus_delivery_gazebo', 'config',
                           'campus_layout.yaml')) as f:
        layout = yaml.safe_load(f)
    dyn = mission['dynamic']
    planner, _ = build_planner(mission, layout, time_limit_s=0.2)
    gen = ParcelGenerator(delivery_candidates(layout), dyn['seed'])
    pending, t, pos, nxt, done = gen.make(dyn['initial_parcels']), 0.0, 'distribution_center', \
        dyn['every_s'], []

    def spawn():
        nonlocal nxt, pending
        while gen.count < dyn['max_parcels'] and t >= nxt:
            pending += gen.make(1)
            nxt += dyn['every_s']
    for _ in range(100):
        if not pending:
            if gen.count >= dyn['max_parcels']:
                break
            t = nxt
        spawn()
        tour = replan_from(planner, pending, pos, t).tours[0]
        t = tour.load_start_s
        spawn()
        tour = replan_from(planner, pending, tour.depot_location, t,
                           loading_at=tour.depot_stop).tours[0]
        assert len(tour.deliveries) <= planner.cfg.capacity
        t, pos = tour.end_s, tour.deliveries[-1].location
        ids = {d.delivery_id for d in tour.deliveries}
        pending = [d for d in pending if d.delivery_id not in ids]
        done += ids
    assert sorted(done) == sorted(f'P{i}' for i in range(1, dyn['max_parcels'] + 1))


def _campus():
    import os
    import yaml
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, '..', 'config', 'mobile_depot_dynamic.yaml')) as f:
        mission = yaml.safe_load(f)
    with open(os.path.join(here, '..', '..', 'campus_delivery_gazebo', 'config',
                           'campus_layout.yaml')) as f:
        layout = yaml.safe_load(f)
    return mission, layout


def test_pinned_parcels_stay_in_first_tour():
    """Parcels already on board are delivered in the first tour, after the top-up."""
    sched = [DepotStop('mid', 0.0)]
    ds = deliveries(['w1', 'e1', 'e2', 'w2', 'm1'])
    plan = MobileDepotPlanner(sched, carrier(start_location='e3'), DIST, LOCS).plan(
        ds, pinned=['D0', 'D3'])
    assert all_delivered(plan, ds)
    first = {d.delivery_id for d in plan.tours[0].deliveries}
    assert {'D0', 'D3'} <= first and len(first) <= 3
    with pytest.raises(ValueError):
        MobileDepotPlanner(sched, carrier(capacity=1), DIST, LOCS).plan(ds, pinned=['D0', 'D3'])


def test_top_up_when_the_depot_is_on_the_way():
    """Carrier at m1 with one parcel for e1; depot parked at mid holds one for e2."""
    from campus_delivery_tasks.mobile_depot import check_top_up
    planner = MobileDepotPlanner([DepotStop('mid', 0.0)], carrier(), DIST, LOCS)
    on_board, at_depot = [Delivery('A', 'e1')], [Delivery('B', 'e2')]
    chk = check_top_up(planner, on_board, at_depot, 'm1', 100.0)
    assert chk.reload and chk.extra == ['B']
    assert chk.gain_s > 30.0
    first = chk.plan.tours[0]
    assert first.depot_location == 'mid'
    assert {d.delivery_id for d in first.deliveries} == {'A', 'B'}
    # continue = m1 -> e1, back to mid, -> e2 ; top up = m1 -> mid -> e1 -> e2
    cont = 100 + DIST('m1', 'e1') + 5 + DIST('e1', 'mid') + 10 + DIST('mid', 'e2') + 5
    assert chk.continue_finish_s == pytest.approx(cont, abs=1e-6)


def test_no_top_up_for_a_long_detour():
    """The depot is far west and the on-board parcel is next door: carry on."""
    from campus_delivery_tasks.mobile_depot import check_top_up
    planner = MobileDepotPlanner([DepotStop('west', 0.0)], carrier(), DIST, LOCS)
    chk = check_top_up(planner, [Delivery('A', 'e2')], [Delivery('B', 'w1')], 'e1', 0.0)
    assert not chk.reload
    assert [d.delivery_id for d in chk.continue_order] == ['A']
    # nothing on the depot: never turn back
    chk = check_top_up(planner, [Delivery('A', 'e2')], [], 'e1', 0.0)
    assert not chk.reload and chk.plan is None


def test_top_up_respects_the_margin():
    """A gain smaller than min_gain_s is not worth turning back for."""
    from campus_delivery_tasks.mobile_depot import check_top_up
    planner = MobileDepotPlanner([DepotStop('mid', 0.0)], carrier(), DIST, LOCS)
    chk = check_top_up(planner, [Delivery('A', 'e1')], [Delivery('B', 'e2')], 'm1', 0.0)
    assert chk.reload
    chk = check_top_up(planner, [Delivery('A', 'e1')], [Delivery('B', 'e2')], 'm1', 0.0,
                       min_gain_s=chk.gain_s + 1.0)
    assert not chk.reload


def test_delivery_candidates_and_random_deliveries():
    from campus_delivery_tasks.mobile_depot import build_planner, delivery_candidates
    mission, layout = _campus()
    cands = delivery_candidates(layout)
    assert 'distribution_center' not in cands
    named = [k for k, v in layout['locations'].items() if not v.get('demo')]
    assert 'garden_cafe' in cands and len(cands) == len(named) - 1
    mission = {**mission, 'random_deliveries': {'count': 6, 'seed': 2}}
    _, ds = build_planner(mission, layout)
    assert [d.delivery_id for d in ds] == [f'R{i}' for i in range(1, 7)]
    assert all(d.location in cands for d in ds)
    _, again = build_planner(mission, layout)
    assert ds == again                      # the seed makes it repeatable


def test_simulated_top_up_saves_time():
    """Offline dynamic mission (seed 4, 15 parcels): topping up on the way pays off."""
    from campus_delivery_tasks.mobile_depot import (build_planner, delivery_candidates,
                                                    ParcelGenerator, simulate)
    mission, layout = _campus()
    planner, _ = build_planner(mission, layout)
    gen = ParcelGenerator(delivery_candidates(layout), 4)
    parcels = [(0.0, d) for d in gen.make(5)] + [
        (20.0 * (i + 1), d) for i, d in enumerate(gen.make(10))]
    plain = simulate(planner, parcels, top_up=False)
    smart = simulate(planner, parcels, top_up=True)
    ids = sorted(d.delivery_id for _, d in parcels)
    assert sorted(plain.delivered) == ids and sorted(smart.delivered) == ids
    assert smart.top_ups >= 1
    assert smart.finish_s < plain.finish_s - 60.0
    for r in (plain, smart):
        assert r.reloads >= len(ids) / planner.cfg.capacity
