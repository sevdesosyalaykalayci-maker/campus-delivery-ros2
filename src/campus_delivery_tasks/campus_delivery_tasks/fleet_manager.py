"""
Fleet manager node (Aşama 6.6 - first version).

Receives cargo requests on the ``/fleet/submit_requests`` service, allocates them to the
robots and orders the stops with :mod:`campus_delivery_tasks.planning`, and publishes the
resulting plans on ``/fleet/plans``.  Execution through Nav2 (NavigateThroughPoses) comes
in Aşama 7.4.
"""
import os

from ament_index_python.packages import get_package_share_directory
from campus_delivery_interfaces.msg import DeliveryPlan, PlanStop
from campus_delivery_interfaces.srv import SubmitCargoRequests
import rclpy
from rclpy.node import Node
import yaml

from .planning import DROPOFF, load_locations, Planner, PlannerConfig, Request, RobotSpec

ACTIONS = {'pickup': PlanStop.PICKUP, DROPOFF: PlanStop.DROPOFF}


class FleetManager(Node):

    def __init__(self):
        super().__init__('fleet_manager')
        layout_file = self.declare_parameter('layout_file', '').value or os.path.join(
            get_package_share_directory('campus_delivery_gazebo'), 'config', 'campus_layout.yaml')
        with open(layout_file) as f:
            self.locations = load_locations(yaml.safe_load(f))

        robots = []
        for rid in self.declare_parameter('robot_ids', ['heavy', 'agile']).value:
            robots.append(RobotSpec(
                rid,
                self.declare_parameter(f'{rid}.capacity_kg', 10.0).value,
                self.declare_parameter(f'{rid}.speed_mps', 1.0).value,
                self.declare_parameter(f'{rid}.fits_narrow', False).value,
                self.declare_parameter(f'{rid}.start_location', 'distribution_center').value))
        cfg = PlannerConfig(
            service_time_s=self.declare_parameter('service_time_s', 20.0).value,
            priority_weight=self.declare_parameter('priority_weight', 0.05).value)
        self.planner = Planner(robots, self.locations, config=cfg)

        self.plan_pub = self.create_publisher(DeliveryPlan, '/fleet/plans', 10)
        self.create_service(SubmitCargoRequests, '/fleet/submit_requests', self.on_submit)
        self.get_logger().info(
            f'fleet manager ready: robots={[r.robot_id for r in robots]}, '
            f'{len(self.locations)} locations')

    def on_submit(self, request, response):
        reqs = [Request(r.id, r.weight_kg, r.pickup_location, r.dropoff_location,
                        max(1, int(r.priority))) for r in request.requests]
        try:
            plans, rejected = self.planner.plan(reqs)
        except ValueError as e:
            response.accepted = False
            response.message = str(e)
            return response

        for plan in plans.values():
            msg = DeliveryPlan(robot_id=plan.robot_id,
                               estimated_distance_m=float(plan.distance_m),
                               estimated_duration_s=float(plan.duration_s))
            msg.stops = [PlanStop(location=s.location, action=ACTIONS[s.action],
                                  request_id=s.request_id) for s in plan.stops]
            response.plans.append(msg)
            self.plan_pub.publish(msg)
            route = ' -> '.join(f'{s.action[0].upper()}:{s.request_id}@{s.location}'
                                for s in plan.stops) or '(idle)'
            self.get_logger().info(
                f'[{plan.robot_id}] {plan.distance_m:.1f} m, {plan.duration_s:.0f} s: {route}')
        response.rejected_request_ids = rejected
        response.accepted = len(rejected) < len(reqs)
        response.message = f'{len(reqs) - len(rejected)} planned, {len(rejected)} rejected'
        return response


def main():
    rclpy.init()
    node = FleetManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
