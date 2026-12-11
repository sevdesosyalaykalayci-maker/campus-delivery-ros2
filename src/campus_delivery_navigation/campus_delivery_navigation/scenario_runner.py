"""
scenario_runner: replay a timed test scenario on the running system.

    ros2 run campus_delivery_navigation scenario_runner --ros-args \
        -p scenario:=<share>/config/scenarios/demo.yaml -p use_sim_time:=true

Scenario file (times in seconds of SIM time, counted from the moment the fleet manager's
/fleet/submit_requests service is available; a scenario WITHOUT submit events, e.g.
config/scenarios/depot.yaml for Task 4's depot mode that runs with fleet:=false, starts as
soon as the sim clock runs):

    events:
      - {t: 0,   submit: [[REQ-1, 25.0, distribution_center, engineering, 2], ...]}
      - {t: 60,  close: square_center}       # -> /fleet/blocked_paths "close:square_center"
      - {t: 240, open: square_center}

``submit`` rows are [id, weight_kg, pickup, dropoff, priority].  Every event is logged, so
one launch gives a repeatable run for the metrics (nav_metrics CSV).
"""
import os
from typing import List

from ament_index_python.packages import get_package_share_directory
from campus_delivery_interfaces.msg import CargoRequest
from campus_delivery_interfaces.srv import SubmitCargoRequests
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import yaml


def load_events(path: str) -> List[dict]:
    """Events of a scenario file sorted by time; raises ValueError for unknown kinds."""
    with open(path) as f:
        events = yaml.safe_load(f).get('events', [])
    for e in events:
        kinds = [k for k in ('submit', 'close', 'open') if k in e]
        if 't' not in e or len(kinds) != 1:
            raise ValueError(f'bad event {e}: needs t and exactly one of submit/close/open')
    return sorted(events, key=lambda e: float(e['t']))


def needs_fleet(events: List[dict]) -> bool:
    """Whether a scenario sends cargo requests (and so must wait for fleet_manager)."""
    return any('submit' in e for e in events)


def to_requests(rows) -> List[CargoRequest]:
    return [CargoRequest(id=str(i), weight_kg=float(w), pickup_location=str(p),
                         dropoff_location=str(d), priority=int(pr))
            for i, w, p, d, pr in rows]


class ScenarioRunner(Node):

    def __init__(self):
        super().__init__('scenario_runner')
        default = os.path.join(get_package_share_directory('campus_delivery_navigation'),
                               'config', 'scenarios', 'demo.yaml')
        path = self.declare_parameter('scenario', default).value
        self.events = load_events(path)
        self.client = self.create_client(SubmitCargoRequests, '/fleet/submit_requests')
        self.block_pub = self.create_publisher(String, '/fleet/blocked_paths', 10)
        self.t0 = None
        self.needs_fleet = needs_fleet(self.events)
        self.get_logger().info(f'{len(self.events)} events from {path}'
                               + ('' if self.needs_fleet else ' (no fleet_manager needed)'))
        self.create_timer(0.5, self._tick)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _tick(self):
        if self.t0 is None:
            if not self.needs_fleet:
                if self._now() <= 0.0:        # /clock not running yet
                    return
            elif not self.client.service_is_ready():
                self.get_logger().info('waiting for /fleet/submit_requests...',
                                       throttle_duration_sec=10.0)
                return
            self.t0 = self._now()
            self.get_logger().info('scenario started')
        while self.events and self._now() - self.t0 >= float(self.events[0]['t']):
            self._run(self.events.pop(0))
        if not self.events:
            self.get_logger().info('scenario finished (all events sent)', once=True)

    def _run(self, e: dict):
        t = f't={float(e["t"]):.0f}s'
        if 'submit' in e:
            req = SubmitCargoRequests.Request()
            req.requests = to_requests(e['submit'])
            fut = self.client.call_async(req)
            fut.add_done_callback(lambda f: self.get_logger().info(
                f'{t} submit -> {f.result().message if f.result() else "no answer"}'))
        else:
            action = 'close' if 'close' in e else 'open'
            self.block_pub.publish(String(data=f'{action}:{e[action]}'))
            self.get_logger().info(f'{t} {action} {e[action]}')


def main():
    rclpy.init()
    node = ScenarioRunner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
