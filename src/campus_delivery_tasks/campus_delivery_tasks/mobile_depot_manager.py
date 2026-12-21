"""
mobile_depot_manager: deliveries with a moving depot (heavy) and a carrier (agile).

* Plans the carrier's tours with :mod:`campus_delivery_tasks.mobile_depot`.
* ``drive_depot:=true`` (default): drives the depot robot along ``depot_schedule`` with
  ``/<depot>/navigate_to_pose`` (it leaves stop k at ``depart`` and drives to stop k+1).
  It parks *beside* the stop (``depot_pose`` in the mission or ``depot_offset_m``, default
  2.5 m to the left), so the stop itself stays free for a delivery there.  A failed leg is
  retried; the depot does not leave while the carrier is loading at it.
* Runs the carrier tour by tour:

      go to the loading pose beside the depot stop (``/<carrier>/navigate_to_pose``;
      ``loading_pose`` in the mission or ``loading_offset_m`` to the side of the stop, so
      the carrier never blocks the depot's own goal) -> wait until the depot is there
      (pose from /fleet/robot_status within ``rendezvous_radius_m`` of its parking pose or
      of the carrier) and its ``arrive`` time has come -> load (``load_time_s``) -> the
      tour's drop-offs one by one through plan_executor (``/fleet/plans``) -> next tour

* **En-route top-up** (mission ``top_up.enabled``, default on): after every hand-over that
  leaves parcels on board, :func:`check_top_up` compares "carry on" with "drive to the
  depot now, take extra parcels up to the capacity, deliver both".  If topping up
  finishes all known parcels at least ``top_up.min_gain_s`` earlier, the carrier turns
  to the depot with the parcels still on board.
* **Live path costs** (``live_path_costs:=true``, default): distances are Nav2 path
  lengths from the carrier's planner (``compute_path_to_pose``), computed for all
  location pairs before the mission starts and refreshed while the carrier stands still;
  before each top-up decision the legs from the carrier's current place are recomputed
  first.  Pairs without a result use the straight line.

* If the depot is not at the rendezvous before it leaves, the remaining deliveries are
  re-planned from the carrier's position and the current mission time.
* Carrier plans are only published once plan_executor subscribes to ``/fleet/plans``; a
  plan that plan_executor does not acknowledge on ``/<robot>/plan_execution`` within
  ``resend_after_s`` is published again.

**Fixed tours** (mission ``fixed_tours``, the "3 tours" scenario, KAMPUS_PLANI §6.8): no
planning and no schedule times.  Every tour the depot loads at the station, drives to its own
stop, hands over its heavy parcel (``unload_time_s``) and holds there until the carrier has
loaded; then it drives back to the station.  The carrier goes to the loading pose beside the
depot's stop, waits for the depot, loads (``load_time_s``) and drops its parcels in the
given order (one plan through plan_executor).  See :mod:`campus_delivery_tasks.fixed_tours`.

Outputs ``/fleet/depot_mission`` (std_msgs/String, JSON, transient local): plan + progress.
Mission time 0 = the first moment sim time is running and plan_executor is connected.
"""
import json
import math
import os
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from campus_delivery_interfaces.msg import DeliveryPlan, PlanStop, RobotStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
import yaml

from .fixed_tours import describe_fixed, load_fixed_tours, timeline_table
from .mobile_depot import (build_planner, check_top_up, clear_of_buildings, delivery_candidates,
                           DepotPlan, describe, ParcelGenerator, replan_from, side_pose)
from .path_costs import LivePathCosts

TERMINAL = ('succeeded', 'failed', 'canceled')


def _fmt(stops):
    """Stop strings exactly as plan_executor reports them in plan_execution."""
    return [f'{"P" if a == PlanStop.PICKUP else "D"}:{rid}@{loc}' for loc, a, rid in stops]


class _Sent:
    """A plan published on /fleet/plans that we wait for."""

    def __init__(self, robot, stops, t):
        self.robot, self.stops, self.fmt = robot, stops, _fmt(stops)
        self.sent_t, self.acked, self.attempts = t, False, 1


class MobileDepotManager(Node):

    def __init__(self):
        super().__init__('mobile_depot_manager')
        share = get_package_share_directory
        p = self.declare_parameter
        mission_file = p('mission_file', '').value or os.path.join(
            share('campus_delivery_tasks'), 'config', 'mobile_depot.yaml')
        layout_file = p('layout_file', '').value or os.path.join(
            share('campus_delivery_gazebo'), 'config', 'campus_layout.yaml')
        matrix_file = p('distance_matrix_file', '').value
        self.depot = p('depot_robot', 'heavy').value
        self.carrier = p('carrier_robot', 'agile').value
        self.drive_depot = bool(p('drive_depot', True).value)
        self.radius = float(p('rendezvous_radius_m', 3.0).value)
        self.offset = float(p('loading_offset_m', -2.5).value)    # + left / - right of stop
        self.depot_offset = float(p('depot_offset_m', 2.5).value)
        self.depot_clearance = float(p('depot_clearance_m', 2.5).value)   # from facades
        self.resend_after = float(p('resend_after_s', 5.0).value)
        self.live_costs = bool(p('live_path_costs', True).value)
        self.costs_startup_timeout = float(p('path_costs_startup_timeout_s', 120.0).value)

        with open(mission_file) as f:
            self.mission = yaml.safe_load(f)
        with open(layout_file) as f:
            self.layout = yaml.safe_load(f)
        self.matrix = None
        if matrix_file:
            with open(matrix_file) as f:
                self.matrix = yaml.safe_load(f)
        self.fixed = load_fixed_tours(self.mission, self.layout)
        if self.fixed is not None:
            # fixed tours: nothing to plan, so no path costs either
            self.live_costs = False
            car = self.mission.get('carrier') or {}
            self.fx_load = float(car.get('load_time_s', 10.0))
            self.fx_unload = float(car.get('unload_time_s', 10.0))
            self.fx_dphase, self.fx_dphase_t, self.fx_dtour = 'init', 0.0, 0
            self.fx_loaded = set()          # tours whose parcels the carrier has taken
            self.fx_events = [{} for _ in self.fixed.tours]
            self.fx_depot_ok = True         # last depot leg reached its goal
        if self.live_costs and self.matrix is None:
            self.matrix = {}
        if self.fixed is None:
            self.planner, self.deliveries = build_planner(self.mission, self.layout,
                                                          self.matrix)
            self.schedule = self.planner.schedule
        else:
            self.planner, self.deliveries, self.schedule = None, [], []
        self.poses_layout = {k: tuple(v['pose']) for k, v in self.layout['locations'].items()}
        self.costs = None
        if self.live_costs:
            self.costs = LivePathCosts(self, self.carrier, self.poses_layout, self.matrix)
            self.costs.request(self.costs.all_pairs())
        self.costs_wait_since = None
        self.decide_pairs = []

        top = self.mission.get('top_up') or {}
        self.top_up = bool(top.get('enabled', True))
        self.top_up_gain = float(top.get('min_gain_s', 5.0))
        self.top_ups = 0

        # dynamic mode: random parcels keep arriving, route recomputed at every reload
        dyn = self.mission.get('dynamic') or {}
        self.dynamic = bool(dyn.get('enabled', False))
        self.dyn_initial = int(dyn.get('initial_parcels', 5))
        self.dyn_every = float(dyn.get('every_s', 20.0))
        self.dyn_max = int(dyn.get('max_parcels', 15))
        self.gen = ParcelGenerator(dyn.get('candidates') or delivery_candidates(self.layout),
                                   dyn.get('seed'))
        self.pending = []              # parcels not delivered yet (on the depot or on board)
        self.onboard = []              # on the carrier, in hand-over order
        self.next_spawn = math.inf
        self.here = self.planner.cfg.start_location if self.planner else ''

        self.plan_pub = self.create_publisher(DeliveryPlan, '/fleet/plans', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '/fleet/depot_mission', latched)
        self.create_subscription(RobotStatus, '/fleet/robot_status', self._on_status, 10)
        self.create_subscription(String, f'/{self.carrier}/plan_execution',
                                 lambda m: self._on_exec(self.carrier, m), 10)
        self.nav = {r: ActionClient(self, NavigateToPose, f'/{r}/navigate_to_pose')
                    for r in (self.carrier, self.depot)}
        self.nav_no = dict.fromkeys(self.nav, 0)  # invalidates results of replaced goals
        self.clear_clients = {}

        self.poses = {}
        self.t0 = None
        self.plan = None
        self.tour_i = 0
        # to_depot | waiting | loading | delivering | deciding | returning | idle | done
        self.phase = 'init'
        self.phase_t = 0.0
        self.sent = {}           # robot -> _Sent awaiting a terminal plan_execution
        self.delivered, self.missed = [], []
        self.depot_idx = -1
        self.depot_parked = False
        self.depot_hold_logged = False
        self.warned_no_status = False
        self.wait_ticks = 0
        self.create_timer(0.5, self._tick)
        if self.fixed is not None:
            self.get_logger().info(f'fixed tours: depot={self.depot}, carrier={self.carrier}, '
                                   + describe_fixed(self.fixed))
            return
        self.get_logger().info(
            f'mobile depot: depot={self.depot}, carrier={self.carrier}, '
            f'{len(self.schedule)} depot stops, {len(self.deliveries)} deliveries, '
            f'capacity {self.planner.cfg.capacity}, top-up {"on" if self.top_up else "off"}, '
            f'path costs {"live Nav2" if self.live_costs else "matrix/straight line"}')

    # ------------------------------------------------------------------ helpers
    def _elapsed(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9 - self.t0

    def _publish_plan(self, robot, stops):
        msg = DeliveryPlan(robot_id=robot)
        msg.stops = [PlanStop(location=loc, action=a, request_id=rid) for loc, a, rid in stops]
        self.plan_pub.publish(msg)

    def _send(self, robot, stops):
        self._publish_plan(robot, stops)
        self.sent[robot] = _Sent(robot, stops, self._elapsed())

    def _loading_pose(self, stop):
        if stop.loading_pose is not None:
            return stop.loading_pose
        return side_pose(self.poses_layout[stop.location], self.offset)

    def _depot_pose(self, stop):
        if stop.depot_pose is not None:
            return stop.depot_pose
        return clear_of_buildings(side_pose(self.poses_layout[stop.location], self.depot_offset),
                                  self.layout.get('buildings', {}), self.depot_clearance)

    def _depot_here(self, stop) -> bool:
        pose = self.poses.get(self.depot)
        if pose is None:
            if not self.warned_no_status:
                self.get_logger().warn(f'no /fleet/robot_status for {self.depot}: '
                                       'trusting the schedule times only')
                self.warned_no_status = True
            return True
        x, y, _ = self._depot_pose(stop)
        if math.hypot(pose[0] - x, pose[1] - y) <= self.radius:
            return True
        me = self.poses.get(self.carrier)
        return me is not None and math.hypot(pose[0] - me[0], pose[1] - me[1]) <= self.radius

    def _publish_state(self):
        if self.fixed is not None:
            self._fx_publish_state()
            return
        tours = []
        for t in (self.plan.tours if self.plan else []):
            tours.append({'depot_stop': t.depot_stop, 'depot_location': t.depot_location,
                          'load_at_s': round(t.load_start_s, 1),
                          'deliveries': [d.delivery_id for d in t.deliveries],
                          'locations': [d.location for d in t.deliveries],
                          'eta_s': [round(x, 1) for x in t.delivery_times_s]})
        data = {'elapsed_s': round(self._elapsed(), 1) if self.t0 is not None else None,
                'phase': self.phase, 'tour': self.tour_i, 'depot_stop': self.depot_idx,
                'depot_parked': self.depot_parked,
                'planned_finish_s': round(self.plan.finish_s, 1) if self.plan else None,
                'tours': tours, 'delivered': self.delivered, 'missed': self.missed,
                'rejected': self.plan.rejected if self.plan else [],
                'pending': [f'{d.delivery_id}@{d.location}' for d in self.pending],
                'on_board': [d.delivery_id for d in self.onboard], 'top_ups': self.top_ups,
                'dynamic': self.dynamic}
        self.state_pub.publish(String(data=json.dumps(data)))

    def _set_phase(self, phase):
        self.phase, self.phase_t = phase, self._elapsed()
        self.get_logger().info(f'[{self.carrier}] tour {self.tour_i + 1}: {phase}')
        self._publish_state()

    # ---------------------------------------------------------------- callbacks
    def _on_status(self, msg: RobotStatus):
        self.poses[msg.robot_id] = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _on_exec(self, robot, msg: String):
        sent = self.sent.get(robot)
        if sent is None:
            return
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if data.get('stops') != sent.fmt:
            return
        sent.acked = True
        if data.get('state') not in TERMINAL:
            return
        del self.sent[robot]
        if self.fixed is not None:
            self._fx_plan_done(data)
            return
        if self.phase == 'delivering' and self.onboard:
            missed = set(data.get('missed_stops', []))
            n = len(sent.stops)
            for k, d in enumerate(self.onboard[:n]):
                (self.missed if k in missed else self.delivered).append(d.delivery_id)
            done = {d.delivery_id for d in self.onboard[:n]}
            self.here = self.onboard[0].location
            self.onboard = self.onboard[n:]
            self.pending = [p for p in self.pending if p.delivery_id not in done]
            self._after_handover()

    # ------------------------------------------------------ navigate_to_pose legs
    def _navigate(self, robot, pose, label, on_done, attempt=1, max_attempts=3, delay=3.0):
        """
        Send ``robot`` to ``pose``; ``on_done(ok)`` after up to ``max_attempts`` attempts.

        Before a retry the robot's costmaps are cleared (a stale obstacle or the other
        robot's old footprint is the usual reason for "Start occupied" / no path).
        """
        x, y, yaw = pose
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        self.nav_no[robot] += 1
        no = self.nav_no[robot]
        client = self.nav[robot]
        if not client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error(f'/{robot}/navigate_to_pose not available')
            on_done(False)
            return
        self.get_logger().info(f'[{robot}] -> {label} ({x:.1f}, {y:.1f})')

        def finished(ok):
            if no != self.nav_no[robot]:
                return                                  # replaced by a newer goal
            if not ok and attempt < max_attempts:
                self.get_logger().warn(f'[{robot}] {label} failed, clearing costmaps, '
                                       f'retry {attempt}/{max_attempts - 1} in {delay:.0f} s')
                self._clear_costmaps(robot)
                timer = None

                def retry():
                    timer.cancel()
                    if no == self.nav_no[robot]:
                        self._navigate(robot, pose, label, on_done, attempt + 1,
                                       max_attempts, delay)
                timer = self.create_timer(delay, retry)
                return
            on_done(ok)

        def accepted(fut):
            handle = fut.result()
            if handle is None or not handle.accepted:
                finished(False)
                return
            handle.get_result_async().add_done_callback(
                lambda f: finished(f.result().status == GoalStatus.STATUS_SUCCEEDED))
        client.send_goal_async(goal).add_done_callback(accepted)

    def _clear_costmaps(self, robot):
        for which in ('global_costmap', 'local_costmap'):
            name = f'/{robot}/{which}/clear_entirely_{which}'
            key = (robot, which)
            if key not in self.clear_clients:
                self.clear_clients[key] = self.create_client(ClearEntireCostmap, name)
            cli = self.clear_clients[key]
            if cli.service_is_ready():
                cli.call_async(ClearEntireCostmap.Request())

    def _go_to_loading_pose(self):
        stop = self.schedule[self.plan.tours[self.tour_i].depot_stop]

        def done(ok):
            if self.phase != 'to_depot':
                return
            if not ok:
                self.get_logger().warn('could not reach the loading pose; waiting where we are')
            self._set_phase('waiting')
        self._navigate(self.carrier, self._loading_pose(stop),
                       f'loading pose beside {stop.location}', done)

    # --------------------------------------------------------------------- logic
    def _at_depot(self):
        ob = {d.delivery_id for d in self.onboard}
        return [d for d in self.pending if d.delivery_id not in ob]

    def _deliver_next(self):
        """
        Hand over the next on-board parcel(s): one place per plan, a decision after each.

        Parcels for the same place go in one plan: a separate goal at the place where the
        carrier already stands gives Nav2 an empty path and fails.
        """
        loc = self.onboard[0].location
        same = []
        for d in self.onboard:
            if d.location != loc:
                break
            same.append(d)
        self._send(self.carrier, [(loc, PlanStop.DROPOFF, d.delivery_id) for d in same])
        self._set_phase('delivering')

    def _after_handover(self):
        if not self.onboard:
            self.tour_i += 1
            self._start_tour()
            return
        if not (self.top_up and self._at_depot()):
            self._deliver_next()
            return
        # refresh the legs from here first (the carrier stands still now)
        self.decide_pairs = []
        if self.costs is not None:
            targets = {d.location for d in self.pending} | {s.location for s in self.schedule}
            self.decide_pairs = [(self.here, b) for b in sorted(targets)]
            self.costs.request(self.decide_pairs, urgent=True)
        self._set_phase('deciding')

    def _decide_top_up(self):
        t = self._elapsed()
        chk = check_top_up(self.planner, self.onboard, self._at_depot(), self.here, t,
                           self.top_up_gain)
        on = [d.delivery_id for d in self.onboard]
        if chk.reload:
            self.top_ups += 1
            self.get_logger().info(
                f'TOP-UP at {t:.0f} s: {on} on board, taking {chk.extra} on the way '
                f'(all done {chk.continue_finish_s:.0f} s -> {chk.reload_finish_s:.0f} s, '
                f'gain {chk.gain_s:.0f} s):\n' + describe(chk.plan))
            self.plan, self.tour_i = chk.plan, 0
            self._set_phase('to_depot')
            self._go_to_loading_pose()
            return
        self.get_logger().info(
            f'no top-up at {t:.0f} s with {on} on board: carry on '
            f'(all done {chk.continue_finish_s:.0f} s, top-up would be '
            f'{chk.reload_finish_s:.0f} s)')
        self.onboard = list(chk.continue_order)
        self._deliver_next()

    def _finish(self):
        self._set_phase('done')
        planned = '' if self.dynamic else f' (planned {self.plan.finish_s:.0f} s)'
        self.get_logger().info(f'mission done at {self._elapsed():.0f} s{planned}: '
                               f'delivered {self.delivered}, missed {self.missed}')

    def _start_tour(self):
        if self.dynamic:
            self._start_dynamic_tour()
            return
        if self.tour_i >= len(self.plan.tours) and self.pending and self.phase != 'returning':
            self._replan(self.here)           # parcels left after a missed rendezvous
            return
        if self.tour_i >= len(self.plan.tours):
            final = self.plan.final_depot_stop
            if final is not None and self.phase != 'returning':
                self._set_phase('returning')
                loc = self.schedule[final].location
                self._send(self.carrier, [(loc, PlanStop.TRANSFER, 'return')])
                return
            self._finish()
            return
        self._set_phase('to_depot')
        self._go_to_loading_pose()

    def _start_dynamic_tour(self):
        """Dynamic mode: plan every waiting parcel from scratch, go to the first rendezvous."""
        t = self._elapsed()
        if not self.pending:
            if self.gen.count >= self.dyn_max:
                self._finish()
            elif self.phase != 'idle':
                self._set_phase('idle')                 # wait for the next parcel
            return
        self.plan = replan_from(self.planner, self.pending, self.here, t)
        self.tour_i = 0
        self.get_logger().info(f'route for {len(self.pending)} waiting parcels from '
                               f'{self.here} at {t:.0f} s:\n' + describe(self.plan))
        if not self.plan.tours:
            self.get_logger().error('no depot stop reachable any more for the waiting parcels')
            self.missed += [d.delivery_id for d in self.pending]
            self.pending = []
            self._finish()
            return
        self._set_phase('to_depot')
        self._go_to_loading_pose()

    def _start_loading(self, t):
        if self.dynamic:
            # reload: recompute the route with every parcel that is waiting right now
            w = self.plan.tours[self.tour_i].depot_stop
            stop = self.schedule[w]
            self.here = stop.location
            self.plan = replan_from(self.planner, self.pending, stop.location, t, loading_at=w,
                                    pinned=[d.delivery_id for d in self.onboard])
            self.tour_i = 0
            self.get_logger().info(f'reload at {stop.location}, {len(self.pending)} parcels '
                                   f'waiting, new route:\n' + describe(self.plan))
        self._set_phase('loading')

    def _spawn_parcels(self, t):
        while self.gen.count < self.dyn_max and t >= self.next_spawn:
            new = self.gen.make(1)
            self.pending += new
            self.next_spawn += self.dyn_every
            self.get_logger().info(f'new parcel {new[0].delivery_id} -> {new[0].location} '
                                   f'({len(self.pending)} waiting)')
            self._publish_state()

    def _replan(self, here: str):
        self.here = here
        if self.onboard:
            # rendezvous missed on a top-up trip: hand over what is on board first, the
            # rest is planned once the carrier is empty
            self.get_logger().warn(f'delivering {[d.delivery_id for d in self.onboard]} '
                                   'first, then re-planning')
            self.plan, self.tour_i = DepotPlan(), 0
            self._deliver_next()
            return
        if self.dynamic:
            self._start_dynamic_tour()
            return
        new = replan_from(self.planner, self.pending, here, self._elapsed())
        self.get_logger().warn(f're-planned {len(self.pending)} deliveries from {here}:\n'
                               + describe(new))
        self.missed += new.rejected
        gone = set(new.rejected)
        self.pending = [d for d in self.pending if d.delivery_id not in gone]
        self.plan, self.tour_i = new, 0
        if not new.tours:
            self.missed += [d.delivery_id for d in self.pending]
            self.pending = []
            self._finish()
            return
        self._start_tour()

    def _carrier_loading_at(self, idx) -> bool:
        return (self.phase == 'loading' and self.tour_i < len(self.plan.tours)
                and self.plan.tours[self.tour_i].depot_stop == idx)

    def _drive_depot(self, t):
        nxt = self.depot_idx + 1
        if nxt >= len(self.schedule):
            return
        leave = 0.0 if nxt == 0 else self.schedule[self.depot_idx].depart_s
        if t < leave:
            return
        if self._carrier_loading_at(self.depot_idx):
            if not self.depot_hold_logged:
                self.get_logger().warn(f'[{self.depot}] holding departure: carrier is loading')
                self.depot_hold_logged = True
            return
        stop = self.schedule[nxt]
        self.depot_idx, self.depot_parked, self.depot_hold_logged = nxt, False, False

        def done(ok, idx=nxt):
            if idx != self.depot_idx:
                return
            self.depot_parked = ok
            self.get_logger().info(f'[{self.depot}] depot stop {idx} ({stop.location}): '
                                   + ('parked' if ok else 'NOT reached'))
            self._publish_state()
        window = (stop.depart_s if math.isfinite(stop.depart_s) else stop.arrive_s + 600.0) - t
        self._navigate(self.depot, self._depot_pose(stop), f'depot stop {nxt} {stop.location}',
                       done, max_attempts=max(3, int(window // 10.0)), delay=10.0)
        self._publish_state()

    def _resend_unacked(self, t):
        for sent in self.sent.values():
            if not sent.acked and t - sent.sent_t > self.resend_after:
                sent.attempts += 1
                sent.sent_t = t
                self.get_logger().warn(f'[{sent.robot}] plan not acknowledged by '
                                       f'plan_executor, re-sending ({sent.attempts})')
                self._publish_plan(sent.robot, sent.stops)

    def _tick(self):
        if self.t0 is None:
            now = self.get_clock().now().nanoseconds * 1e-9
            if now <= 0.0:                                    # waiting for /clock
                return
            if self.plan_pub.get_subscription_count() == 0:   # plan_executor not up yet
                self.wait_ticks += 1
                if self.wait_ticks % 10 == 1:
                    self.get_logger().info('waiting for plan_executor on /fleet/plans ...')
                return
            if self.costs is not None and not self.costs.idle:
                # Nav2 path lengths between all places before the clock starts
                if self.costs_wait_since is None:
                    self.costs_wait_since = time.monotonic()
                    self.get_logger().info(f'computing path lengths for '
                                           f'{len(self.costs.queue)} location pairs ...')
                if time.monotonic() - self.costs_wait_since < self.costs_startup_timeout:
                    self.costs.step(True)
                    return
                self.get_logger().warn('path lengths not complete: straight line for the rest')
            if self.costs is not None:
                self.get_logger().info(f'path lengths: {self.costs.done} computed, '
                                       f'{self.costs.failed} failed')
            self.costs_wait_since = None
            self.t0 = now
            if self.fixed is not None:
                self._fx_start()
                return
            self.planner.cfg.start_time_s = 0.0
            if self.dynamic:
                self.pending = self.gen.make(self.dyn_initial)
                self.next_spawn = self.dyn_every
                self.get_logger().info(
                    f'dynamic mode: {self.dyn_initial} parcels now, one every '
                    f'{self.dyn_every:.0f} s up to {self.dyn_max}: '
                    + ', '.join(f'{d.delivery_id}@{d.location}' for d in self.pending))
                self.plan = replan_from(self.planner, self.pending, self.here, 0.0)
            else:
                self.plan = self.planner.plan(self.deliveries)
                self.get_logger().info('plan:\n' + describe(self.plan))
                gone = set(self.plan.rejected)
                self.pending = [d for d in self.deliveries if d.delivery_id not in gone]
                if not self.plan.feasible:
                    self.get_logger().error('no feasible plan: the carrier cannot meet the depot')
            if self.drive_depot:
                self._drive_depot(0.0)
            self._start_tour()
            return
        t = self._elapsed()
        if self.fixed is not None:
            self._resend_unacked(t)
            self._fx_tick(t)
            return
        if self.costs is not None:
            # the carrier's planner_server is free only while the carrier stands still
            still = self.phase in ('waiting', 'loading', 'deciding', 'idle', 'done')
            self.costs.step(still and self.carrier not in self.sent)
            if self.phase in ('waiting', 'loading', 'idle') and self.costs.idle:
                self.costs.request(self.costs.all_pairs())   # keep the matrix fresh
        if self.phase == 'deciding':
            if self.costs_wait_since is None:
                self.costs_wait_since = time.monotonic()
            fresh = self.costs is None or not self.costs.pending(self.decide_pairs)
            if fresh or time.monotonic() - self.costs_wait_since > 15.0:
                self.costs_wait_since = None
                self._decide_top_up()
        if self.dynamic:
            self._spawn_parcels(t)
            if self.phase == 'idle' and self.pending:
                self._start_tour()
        self._resend_unacked(t)
        if self.drive_depot:
            self._drive_depot(t)
        if self.phase == 'waiting':
            stop = self.schedule[self.plan.tours[self.tour_i].depot_stop]
            if t + self.planner.cfg.load_time_s > stop.depart_s:
                self.get_logger().warn(f'no time left to load at {stop.location} before the '
                                       'depot leaves')
                self._replan(stop.location)
            elif t >= stop.arrive_s and self._depot_here(stop):
                self._start_loading(t)
        elif self.phase == 'loading':
            if t - self.phase_t >= self.planner.cfg.load_time_s:
                if self.tour_i >= len(self.plan.tours):
                    self._start_tour()
                    return
                self.onboard = list(self.plan.tours[self.tour_i].deliveries)
                if not self.onboard:
                    self.tour_i += 1
                    self._start_tour()
                    return
                self._deliver_next()
        elif self.phase == 'returning' and self.carrier not in self.sent:
            self._finish()

    # -------------------------------------------------------------- fixed tours
    def _fx_station_pose(self, robot):
        entry = self.layout['locations'][self.fixed.station]
        return tuple(float(v) for v in ((entry.get('bays') or {}).get(robot) or entry['pose']))

    def _fx_set_depot(self, phase):
        self.fx_dphase, self.fx_dphase_t = phase, self._elapsed()
        n = len(self.fixed.tours)
        tour = f'tour {self.fx_dtour + 1}' if self.fx_dtour < n else 'after the last tour'
        self.get_logger().info(f'[{self.depot}] {tour}: {phase}')
        self._publish_state()

    def _fx_start(self):
        self.get_logger().info('fixed tours start (mission time 0)')
        self._fx_depot_to_station()
        self._fx_start_tour()

    def _fx_depot_to_station(self):
        self._fx_set_depot('to_station')

        def done(ok):
            if self.fx_dphase != 'to_station':
                return
            if not ok:
                self.get_logger().warn(f'[{self.depot}] station not reached; going on from here')
            if self.fx_dtour >= len(self.fixed.tours):
                self._fx_set_depot('done')
                self._fx_check_finished()
                return
            self._fx_set_depot('station_loading')
        self._navigate(self.depot, self._fx_station_pose(self.depot),
                       f'station {self.fixed.station}', done, max_attempts=6, delay=10.0)

    def _fx_depot_to_stop(self):
        tour = self.fixed.tours[self.fx_dtour]
        self._fx_set_depot('to_stop')

        def done(ok, i=self.fx_dtour):
            if self.fx_dphase != 'to_stop' or self.fx_dtour != i:
                return
            self.fx_depot_ok = ok
            if not ok:
                self.get_logger().warn(f'[{self.depot}] stop {tour.location} NOT reached; '
                                       'handing over from here')
            self.fx_events[i]['depot_parked'] = self._elapsed()
            self._fx_set_depot('unloading')
        self._navigate(self.depot, self._depot_pose(tour), f'own stop {tour.location}', done,
                       max_attempts=6, delay=10.0)

    def _fx_depot_tick(self, t):
        ph, since = self.fx_dphase, t - self.fx_dphase_t
        if ph == 'station_loading' and since >= self.fixed.station_load_time_s:
            self._fx_depot_to_stop()
        elif ph == 'unloading' and since >= self.fx_unload:
            tour = self.fixed.tours[self.fx_dtour]
            pid = tour.depot_parcel.delivery_id
            (self.delivered if self.fx_depot_ok else self.missed).append(pid)
            self.get_logger().info(f'[{self.depot}] {pid} handed over at {tour.location} '
                                   f'({t:.0f} s); holding until {self.carrier} has loaded')
            self._fx_set_depot('holding')
        elif ph == 'holding' and self.fx_dtour in self.fx_loaded:
            self.fx_dtour += 1
            if self.fx_dtour < len(self.fixed.tours) or self.fixed.depot_return:
                self._fx_depot_to_station()
            else:
                self._fx_set_depot('done')
                self._fx_check_finished()

    def _fx_start_tour(self):
        n = len(self.fixed.tours)
        if self.tour_i >= n:
            if self.fixed.carrier_return:
                self._set_phase('returning')
                self._send(self.carrier, [(self.fixed.station, PlanStop.TRANSFER, 'return')])
            else:
                self._set_phase('done')
                self._fx_check_finished()
            return
        tour = self.fixed.tours[self.tour_i]
        self._set_phase('to_depot')

        def done(ok, i=self.tour_i):
            if self.phase != 'to_depot' or self.tour_i != i:
                return
            if not ok:
                self.get_logger().warn('could not reach the loading pose; waiting where we are')
            self.fx_events[i]['carrier_arrived'] = self._elapsed()
            self._set_phase('waiting')
        self._navigate(self.carrier, self._loading_pose(tour),
                       f'loading pose beside {tour.location}', done)

    def _fx_carrier_tick(self, t):
        if self.phase == 'waiting':
            tour = self.fixed.tours[self.tour_i]
            if (self.fx_dtour == self.tour_i and self.fx_dphase in ('unloading', 'holding')
                    and self._depot_here(tour)):
                self._set_phase('loading')
        elif self.phase == 'loading' and t - self.phase_t >= self.fx_load:
            tour = self.fixed.tours[self.tour_i]
            self.fx_loaded.add(self.tour_i)
            self.fx_events[self.tour_i]['loaded'] = t
            self.onboard = list(tour.carrier)
            if not self.onboard:
                self.fx_events[self.tour_i]['carrier_done'] = t
                self.tour_i += 1
                self._fx_start_tour()
                return
            self._send(self.carrier, [(d.location, PlanStop.DROPOFF, d.delivery_id)
                                      for d in self.onboard])
            self._set_phase('delivering')

    def _fx_plan_done(self, data):
        if self.phase == 'returning':
            self._set_phase('done')
            self._fx_check_finished()
            return
        if self.phase != 'delivering':
            return
        missed = set(data.get('missed_stops', []))
        for k, d in enumerate(self.onboard):
            (self.missed if k in missed else self.delivered).append(d.delivery_id)
        self.here = self.onboard[-1].location
        self.onboard = []
        self.fx_events[self.tour_i]['carrier_done'] = self._elapsed()
        self.tour_i += 1
        self._fx_start_tour()

    def _fx_check_finished(self):
        if self.phase != 'done' or self.fx_dphase != 'done':
            return
        self.get_logger().info(
            f'fixed tours done at {self._elapsed():.0f} s: delivered {self.delivered}, '
            f'missed {self.missed}\n' + timeline_table(self.fx_events))
        self._publish_state()

    def _fx_tick(self, t):
        self._fx_depot_tick(t)
        self._fx_carrier_tick(t)

    def _fx_publish_state(self):
        tours = [{'depot': {'id': tr.depot_parcel.delivery_id, 'location': tr.location,
                            'kg': tr.depot_kg},
                  'carrier': [{'id': d.delivery_id, 'location': d.location, 'kg': kg}
                              for d, kg in zip(tr.carrier, tr.carrier_kg or
                                               [0.0] * len(tr.carrier))],
                  'events_s': {k: round(v, 1) for k, v in ev.items()}}
                 for tr, ev in zip(self.fixed.tours, self.fx_events)]
        data = {'mode': 'fixed_tours',
                'elapsed_s': round(self._elapsed(), 1) if self.t0 is not None else None,
                'phase': self.phase, 'tour': self.tour_i,
                'depot_phase': self.fx_dphase, 'depot_tour': self.fx_dtour,
                'tours': tours, 'delivered': self.delivered, 'missed': self.missed,
                'on_board': [d.delivery_id for d in self.onboard]}
        self.state_pub.publish(String(data=json.dumps(data)))


def main():
    rclpy.init()
    node = MobileDepotManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
