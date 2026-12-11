from campus_delivery_navigation.traffic import (path_ahead, RobotState, TrafficParams,
                                                TrafficRules)
import numpy as np


def line(x0, y0, x1, y1, step=0.1):
    n = int(round(max(abs(x1 - x0), abs(y1 - y0)) / step)) + 1
    return list(zip(np.linspace(x0, x1, n), np.linspace(y0, y1, n)))


def heavy(pose, path, t=0.0):
    return RobotState('heavy', 0.62, 2, pose, path, t)


def agile(pose, path, t=0.0):
    return RobotState('agile', 0.25, 1, pose, path, t)


def test_path_ahead_starts_at_nearest_point_and_is_limited():
    pts = path_ahead(line(0, 0, 10, 0), (3.02, 0.1, 0.0), 2.0)
    assert np.allclose(pts[0], [3.02, 0.1])
    assert abs(pts[1][0] - 3.0) < 1e-9
    assert pts[-1][0] <= 5.0 + 1e-9


def test_crossing_paths_low_priority_waits():
    # heavy drives east along y=0, agile drives north and will cross in front of it
    h = heavy((-3.0, 0.0, 0.0), line(-3, 0, 8, 0))
    a = agile((0.0, -3.0, 1.57), line(0, -3, 0, 8))
    out = TrafficRules().step([h, a], now=0.5)
    assert out == {'heavy': False, 'agile': True}


def test_robot_already_in_the_way_goes_first():
    # agile is already standing on heavy's path and drives off it; heavy must wait
    h = heavy((-3.0, 0.0, 0.0), line(-3, 0, 8, 0))
    a = agile((0.0, 0.0, 1.57), line(0, 0, 0, 8))
    out = TrafficRules().step([h, a], now=0.5)
    assert out == {'heavy': True, 'agile': False}


def test_head_on_low_priority_waits():
    h = heavy((-2.0, 0.0, 0.0), line(-2, 0, 8, 0))
    a = agile((2.0, 0.0, 3.14), line(2, 0, -8, 0))
    out = TrafficRules().step([h, a], now=0.5)
    assert out == {'heavy': False, 'agile': True}


def test_far_apart_or_diverging_no_wait():
    rules = TrafficRules()
    h = heavy((-3.0, 0.0, 0.0), line(-3, 0, -10, 0))
    a = agile((0.0, -3.0, 1.57), line(0, -3, 0, -10))
    assert not any(rules.step([h, a], now=0.5).values())
    far = agile((20.0, 0.0, 3.14), line(20, 0, -8, 0))
    assert not any(rules.step([heavy((-3.0, 0.0, 0.0), line(-3, 0, 8, 0)), far],
                              now=0.5).values())


def test_parked_robot_does_not_make_anyone_wait():
    # heavy has no fresh plan (goal finished): agile must plan around it, not wait
    h = heavy((0.0, 0.0, 0.0), line(-3, 0, 0, 0), t=-10.0)
    a = agile((0.0, -3.0, 1.57), line(0, -3, 0, 8))
    assert not any(TrafficRules().step([h, a], now=0.5).values())


def test_release_after_conflict_disappears():
    p = TrafficParams(release_delay=1.0)
    rules = TrafficRules(p)
    h = heavy((-3.0, 0.0, 0.0), line(-3, 0, 8, 0))
    a = agile((0.0, -3.0, 1.57), line(0, -3, 0, 8))
    assert rules.step([h, a], now=0.0)['agile']
    # heavy has passed and is far east now
    h.pose, h.path, h.path_stamp = (6.0, 0.0, 0.0), line(6, 0, 12, 0), 0.8
    a.path_stamp = 0.8
    assert rules.step([h, a], now=0.8)['agile']          # still within release_delay
    assert not rules.step([h, a], now=2.2)['agile']


def test_deadlock_breaker_swaps_roles():
    p = TrafficParams(max_wait=5.0, swap_time=3.0)
    rules = TrafficRules(p)
    h = heavy((-2.0, 0.0, 0.0), line(-2, 0, 8, 0))
    a = agile((2.0, 0.0, 3.14), line(2, 0, -8, 0))
    t = 0.0
    while t <= 5.0:
        h.path_stamp = a.path_stamp = t
        assert rules.step([h, a], now=t) == {'heavy': False, 'agile': True}
        t += 0.5
    h.path_stamp = a.path_stamp = t
    out = rules.step([h, a], now=t)
    assert out['agile'] is False
    t += 0.5
    h.path_stamp = a.path_stamp = t
    assert rules.step([h, a], now=t) == {'heavy': True, 'agile': False}
    t += 4.0                                             # swap expired -> back to normal
    h.path_stamp = a.path_stamp = t
    assert rules.step([h, a], now=t)['agile'] is True


# ---- same goal (two robots sent to the same stop) -------------------------------------
def test_same_goal_low_priority_waits_and_never_swaps():
    goal = (0.0, -2.5)
    h = heavy((-2.5, 0.0, 0.0), line(-2.5, 0, 0, -2.5))
    a = agile((2.0, 0.0, 3.14), line(2, 0, 0, -2.5))
    h.goal, a.goal = goal, goal
    rules = TrafficRules()
    for t in np.arange(0.0, 60.0, 0.5):        # far beyond max_wait (20 s)
        for r in (h, a):
            r.path_stamp = t
        out = rules.step([h, a], now=t)
        assert out == {'heavy': False, 'agile': True}, t


def test_same_goal_robot_already_at_the_stop_keeps_it():
    goal = (0.0, -2.5)
    h = heavy((-4.0, 0.0, 0.0), line(-4, 0, 0, -2.5))
    a = agile((0.3, -2.0, -1.57), line(0.3, -2.0, 0, -2.5))   # agile is almost there
    h.goal, a.goal = goal, goal
    assert TrafficRules().step([h, a], now=0.5) == {'heavy': True, 'agile': False}


def test_same_goal_far_away_robot_may_still_drive():
    goal = (0.0, -2.5)
    h = heavy((-1.0, 0.0, 0.0), line(-1, 0, 0, -2.5))
    a = agile((15.0, 0.0, 3.14), line(15, 0, 0, -2.5))
    h.goal, a.goal = goal, goal
    assert TrafficRules().step([h, a], now=0.5) == {'heavy': False, 'agile': False}


def test_different_goals_are_not_the_same_stop():
    h = heavy((-2.5, 0.0, 0.0), line(-2.5, 0, -12, -10.3))
    a = agile((2.0, 0.0, 3.14), line(2, 0, -8, -10.5))
    h.goal, a.goal = (-12.0, -10.3), (-8.0, -10.5)
    assert not TrafficRules().same_goal(h, a)
