"""
traffic_manager: robots give way to each other (rules in traffic.py).

One node for the whole fleet.  It sits in every robot's velocity chain, BEFORE the
velocity smoother, so a robot that has to wait slows down smoothly:

    controller_server / behavior_server -> /<ns>/cmd_vel_nav
        -> [traffic_manager: forward, or zero while waiting] -> /<ns>/cmd_vel_gated
        -> velocity_smoother -> /<ns>/cmd_vel

Inputs:  TF (map -> <ns>/base_footprint), /<ns>/received_global_plan (the part of the plan
         the controller is FOLLOWING, in the robot frame), and the END of /<ns>/plan as the
         robot's goal (same-goal rule).  /<ns>/plan also carries Task 4 cost-matrix
         queries, so a plan only counts if it starts at the robot (``goal_start_tolerance``).
Outputs: /<ns>/cmd_vel_gated, /<ns>/yielding (std_msgs/Bool, true while waiting; on change
         and at 2 Hz).  Nav2 goals are not cancelled: the robot only pauses.

ROS parameters: robots, radii, priorities (same order as robots), rate and the
TrafficParams fields (trigger_distance, lookahead, margin, plan_timeout, release_delay,
max_wait, swap_time).
"""
from functools import partial
import math

from campus_delivery_navigation.robot_obstacle_scan import yaw_of
from campus_delivery_navigation.traffic import RobotState, TrafficParams, TrafficRules
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool
import tf2_ros


class TrafficManager(Node):

    def __init__(self):
        super().__init__('traffic_manager')
        names = list(self.declare_parameter('robots', ['heavy', 'agile']).value)
        radii = list(self.declare_parameter('radii', [0.67, 0.31]).value)
        prios = list(self.declare_parameter('priorities', [2, 1]).value)
        params = TrafficParams()
        for f in TrafficParams.__dataclass_fields__:
            setattr(params, f, float(self.declare_parameter(f, getattr(params, f)).value))
        rate = float(self.declare_parameter('rate', 10.0).value)
        self.goal_start_tol = float(self.declare_parameter('goal_start_tolerance', 1.0).value)
        self.rules = TrafficRules(params)
        self.robots = [RobotState(n, float(r), int(p)) for n, r, p in zip(names, radii, prios)]
        self.waiting = {n: False for n in names}
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.cmd_pub, self.yield_pub = {}, {}
        for r in self.robots:
            self.create_subscription(Path, f'/{r.name}/received_global_plan',
                                     partial(self._on_plan, r), 10)
            self.create_subscription(Path, f'/{r.name}/plan', partial(self._on_full_plan, r), 10)
            self.create_subscription(Twist, f'/{r.name}/cmd_vel_nav',
                                     partial(self._on_cmd, r.name), 10)
            self.cmd_pub[r.name] = self.create_publisher(Twist, f'/{r.name}/cmd_vel_gated', 10)
            self.yield_pub[r.name] = self.create_publisher(Bool, f'/{r.name}/yielding', 10)
        self.create_timer(1.0 / rate, self._tick)
        self.create_timer(0.5, self._publish_state)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_plan(self, robot: RobotState, msg: Path):
        # RPP publishes the part of the plan it follows in the robot frame
        # (<ns>/base_footprint); bring it to "map" with the latest TF
        frame = msg.header.frame_id or 'map'
        try:
            t = self.tf_buffer.lookup_transform('map', frame, Time())
        except tf2_ros.TransformException:
            return
        x0, y0 = t.transform.translation.x, t.transform.translation.y
        yaw = yaw_of(t.transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        robot.path = [(x0 + c * p.pose.position.x - s * p.pose.position.y,
                       y0 + s * p.pose.position.x + c * p.pose.position.y) for p in msg.poses]
        robot.path_stamp = self._now()

    def _on_full_plan(self, robot: RobotState, msg: Path):
        if not msg.poses or robot.pose is None:
            return
        first, last = msg.poses[0].pose.position, msg.poses[-1].pose.position
        if math.hypot(first.x - robot.pose[0], first.y - robot.pose[1]) <= self.goal_start_tol:
            robot.goal = (last.x, last.y)

    def _on_cmd(self, name: str, msg: Twist):
        self.cmd_pub[name].publish(Twist() if self.waiting[name] else msg)

    def _tick(self):
        for r in self.robots:
            try:
                t = self.tf_buffer.lookup_transform('map', f'{r.name}/base_footprint', Time())
                p = t.transform.translation
                r.pose = (p.x, p.y, yaw_of(t.transform.rotation))
            except tf2_ros.TransformException:
                r.pose = None
        result = self.rules.step(self.robots, self._now())
        for name, wait in result.items():
            if wait != self.waiting[name]:
                self.waiting[name] = wait
                self.get_logger().info(f'{name}: {"WAITING (giving way)" if wait else "go"}')
                if wait:
                    self.cmd_pub[name].publish(Twist())
                self.yield_pub[name].publish(Bool(data=wait))

    def _publish_state(self):
        for name, wait in self.waiting.items():
            self.yield_pub[name].publish(Bool(data=wait))


def main():
    rclpy.init()
    node = TrafficManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
