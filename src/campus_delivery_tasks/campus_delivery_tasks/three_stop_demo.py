"""
Three-stop demo: one tour of both robots to 3 places drawn from a list of 10.

1. Both robots drive to the station; heavy loads one heavy and two light parcels.
2. heavy delivers the heavy parcel; agile meets it there and takes the light ones.  heavy
   does not count as finished before agile has them.
3. agile delivers the light parcels, one after the other.

The places come from config/three_stop_demo.yaml.  The draw is random but seeded: the same
seed gives the same places, so a run can be repeated (seed -1 = a new one, printed at the
start).  garden_cafe only fits agile and is always its last stop.

    ros2 launch campus_delivery_bringup bringup.launch.py localization:=true start:=station \
        fleet:=false
    ros2 run campus_delivery_tasks three_stop_demo --ros-args -p seed:=1
"""
import json
import math
import os
import random
import sys
import time
from typing import Dict, List, NamedTuple, Sequence

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from campus_delivery_interfaces.msg import DeliveryPlan, PlanStop
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
import yaml

TERMINAL = ('succeeded', 'failed', 'canceled')


class Draw(NamedTuple):
    heavy: str            # drop-off of the heavy parcel = meeting point
    light: List[str]      # agile's drop-offs, in order


def draw_stops(places: Sequence[str], locations: Dict[str, dict], seed: int) -> Draw:
    """Draw 3 different places: one for heavy, two for agile (nearest first)."""
    picked = random.Random(seed).sample(sorted(places), 3)
    heavy = next(p for p in picked if not locations[p].get('narrow_only'))
    here = locations[heavy]['pose']
    light = sorted((p for p in picked if p != heavy), key=lambda p: (
        bool(locations[p].get('narrow_only')),      # behind a narrow gate: last
        math.dist(here[:2], locations[p]['pose'][:2])))
    return Draw(heavy, light)


class ThreeStopDemo(Node):

    def __init__(self):
        super().__init__('three_stop_demo', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        seed = int(self.declare_parameter('seed', -1).value)
        self.seed = seed if seed >= 0 else random.randrange(1000)
        self.timeout = float(self.declare_parameter('timeout_s', 1200.0).value)
        with open(os.path.join(get_package_share_directory('campus_delivery_tasks'),
                               'config', 'three_stop_demo.yaml')) as f:
            self.cfg = yaml.safe_load(f)
        with open(os.path.join(get_package_share_directory('campus_delivery_gazebo'),
                               'config', 'campus_layout.yaml')) as f:
            locations = yaml.safe_load(f)['locations']
        self.draw = draw_stops(self.cfg['places'], locations, self.seed)
        self.pub = self.create_publisher(DeliveryPlan, '/fleet/plans', 10)
        self.exec = {}
        for r in ('heavy', 'agile'):
            self.create_subscription(
                String, f'/{r}/plan_execution',
                lambda m, r=r: self.exec.__setitem__(r, json.loads(m.data)), 10)
        self.nav = ActionClient(self, NavigateToPose, '/agile/navigate_to_pose')
        self.t0 = 0.0
        self.heavy_there = None            # None: on the way, then True / False
        self.handed_over = False
        self.agile_lost = False
        self.delivered = []

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def say(self, text):
        t = self.now() - self.t0
        self.get_logger().info(f'[{int(t // 60):02d}:{int(t % 60):02d}] {text}')

    # ---- steps: generators, advanced by run() after every spin ---------------------------
    def pause(self, seconds):
        end = self.now() + seconds
        while self.now() < end:
            yield

    def drive(self, robot, stops, label):
        """Run a plan with plan_executor; return the stops that were reached."""
        ids = [f'{label}-{s}' for s in stops]
        msg = DeliveryPlan(robot_id=robot, stops=[
            PlanStop(action=PlanStop.DROPOFF, location=s, request_id=i)
            for s, i in zip(stops, ids)])
        want = [f'D:{i}@{s}' for s, i in zip(stops, ids)]
        sent = -math.inf
        while True:
            ex = self.exec.get(robot)
            mine = ex is not None and ex['stops'] == want
            if mine and ex['state'] in TERMINAL:
                if ex['state'] == 'canceled':
                    return []
                return [s for k, s in enumerate(stops) if k not in ex['missed_stops']]
            if not mine and time.monotonic() - sent > 5.0:      # lost message: send again
                self.pub.publish(msg)
                sent = time.monotonic()
            yield

    def agile_to(self, pose, tries=4):
        for _ in range(tries):
            goal = NavigateToPose.Goal(pose=PoseStamped())
            goal.pose.header.frame_id = 'map'
            p = goal.pose.pose
            p.position.x, p.position.y = float(pose[0]), float(pose[1])
            p.orientation.z, p.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
            sent = self.nav.send_goal_async(goal)
            while not sent.done():
                yield
            if sent.result().accepted:
                done = sent.result().get_result_async()
                while not done.done():
                    yield
                if done.result().status == GoalStatus.STATUS_SUCCEEDED:
                    return True
            yield from self.pause(3.0)
        return False

    def heavy_job(self):
        stop = self.draw.heavy
        yield from self.drive('heavy', ['station'], 'load')
        yield from self.pause(self.cfg['load_s'])
        self.say(f'heavy: 1 heavy + 2 light parcels on board, off to {stop}')
        self.heavy_there = bool((yield from self.drive('heavy', [stop], 'H')))
        if not self.heavy_there:
            self.say(f'heavy did not reach {stop}')
            return
        yield from self.pause(self.cfg['unload_s'])
        self.delivered.append(stop)
        self.say(f'heavy: heavy parcel delivered at {stop}')
        while not self.handed_over and not self.agile_lost:
            yield

    def agile_job(self):
        yield from self.drive('agile', ['station'], 'load')
        if not (yield from self.agile_to(self.cfg['meeting'][self.draw.heavy])):
            self.agile_lost = True
            self.say('agile did not reach the meeting point')
            return
        while self.heavy_there is None:
            yield
        if not self.heavy_there:
            return
        yield from self.pause(self.cfg['hand_over_s'])
        self.handed_over = True
        self.say(f'agile: took 2 light parcels from heavy, off to {self.draw.light}')
        got = yield from self.drive('agile', self.draw.light, 'L')
        self.delivered += got
        self.say(f'agile: delivered at {got}')

    def run(self) -> bool:
        while self.now() == 0.0 or self.pub.get_subscription_count() == 0:
            rclpy.spin_once(self, timeout_sec=0.2)
        self.nav.wait_for_server()
        self.t0 = self.now()
        self.say(f'seed {self.seed}: heavy -> {self.draw.heavy}, agile -> {self.draw.light}')
        jobs = [self.heavy_job(), self.agile_job()]
        while jobs and self.now() - self.t0 < self.timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            for job in list(jobs):
                try:
                    next(job)
                except StopIteration:
                    jobs.remove(job)
        self.say(f'{"DONE" if not jobs else "TIME UP"}: {len(self.delivered)}/3 delivered '
                 f'{self.delivered}')
        return len(self.delivered) == 3


def main():
    rclpy.init()
    node = ThreeStopDemo()
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
