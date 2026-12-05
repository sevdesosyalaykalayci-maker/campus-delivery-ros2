"""Send a demo batch of cargo requests to the fleet manager."""
from campus_delivery_interfaces.msg import CargoRequest
from campus_delivery_interfaces.srv import SubmitCargoRequests
import rclpy

DEMO = [  # id, kg, pickup, dropoff, priority
    ('REQ-1', 25.0, 'distribution_center', 'engineering', 2),
    ('REQ-2', 3.0, 'distribution_center', 'garden_cafe', 4),
    ('REQ-3', 12.0, 'distribution_center', 'library', 1),
    ('REQ-4', 2.0, 'distribution_center', 'kare_blok', 5),
    ('REQ-5', 1.5, 'distribution_center', 'albert_long_hall', 3),
    ('REQ-6', 18.0, 'distribution_center', 'dining_hall', 2),
]


def main():
    rclpy.init()
    node = rclpy.create_node('demo_requests')
    client = node.create_client(SubmitCargoRequests, '/fleet/submit_requests')
    if not client.wait_for_service(timeout_sec=10.0):
        node.get_logger().error('/fleet/submit_requests not available')
        return
    req = SubmitCargoRequests.Request()
    req.requests = [CargoRequest(id=i, weight_kg=w, pickup_location=p, dropoff_location=d,
                                 priority=pr) for i, w, p, d, pr in DEMO]
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    res = future.result()
    print(res.message)
    for plan in res.plans:
        stops = ', '.join(f"{'P' if s.action == 0 else 'D'}:{s.request_id}@{s.location}"
                          for s in plan.stops)
        print(f'{plan.robot_id}: {plan.estimated_distance_m:.1f} m '
              f'{plan.estimated_duration_s:.0f} s -> {stops}')
    if res.rejected_request_ids:
        print('rejected:', list(res.rejected_request_ids))
    node.destroy_node()
    rclpy.shutdown()
