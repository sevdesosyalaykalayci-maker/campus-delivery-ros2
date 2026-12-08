"""
distance_matrix: path lengths between all campus locations from Nav2's planner.

    ros2 run campus_delivery_tasks distance_matrix --ros-args -p robot:=agile \
        -p output:=$HOME/campus_delivery_logs/distance_agile.yaml -p use_sim_time:=true

Calls ``/<robot>/compute_path_to_pose`` (planner_id ``GridBased``, ``use_start: true``) for
every ordered pair of ``campus_layout.yaml`` locations and writes ``{a: {b: metres}}``;
``-1`` means no path.  Locations never change, so run it once with the map loaded and pass
the file to ``mobile_depot_manager`` / ``plan_depot`` (``distance_matrix_file`` /
``--matrix``).  Missing pairs fall back to straight-line distance.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
import yaml


def path_length(poses) -> float:
    pts = [(p.pose.position.x, p.pose.position.y) for p in poses]
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def _pose(node, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = node.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def main():
    rclpy.init()
    node = Node('distance_matrix')
    robot = node.declare_parameter('robot', 'agile').value
    layout_file = node.declare_parameter('layout_file', '').value or os.path.join(
        get_package_share_directory('campus_delivery_gazebo'), 'config', 'campus_layout.yaml')
    out = node.declare_parameter('output', '').value or os.path.expanduser(
        f'~/campus_delivery_logs/distance_{robot}.yaml')
    timeout = float(node.declare_parameter('timeout_s', 10.0).value)
    with open(layout_file) as f:
        locs = {k: v['pose'] for k, v in yaml.safe_load(f)['locations'].items()}

    client = ActionClient(node, ComputePathToPose, f'/{robot}/compute_path_to_pose')
    if not client.wait_for_server(timeout_sec=30.0):
        node.get_logger().error(f'/{robot}/compute_path_to_pose not available')
        rclpy.shutdown()
        return
    matrix = {a: {} for a in locs}
    for a, pa in locs.items():
        for b, pb in locs.items():
            if a == b:
                continue
            goal = ComputePathToPose.Goal()
            goal.start, goal.goal = _pose(node, *pa), _pose(node, *pb)
            goal.use_start, goal.planner_id = True, 'GridBased'
            fut = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
            handle = fut.result()
            length = -1.0
            if handle is not None and handle.accepted:
                rfut = handle.get_result_async()
                rclpy.spin_until_future_complete(node, rfut, timeout_sec=timeout)
                res = rfut.result()
                if res is not None and len(res.result.path.poses) > 1:
                    length = round(path_length(res.result.path.poses), 2)
            matrix[a][b] = length
            node.get_logger().info(f'{a} -> {b}: {length} m')
    os.makedirs(os.path.dirname(out) or '.', exist_ok=True)
    with open(out, 'w') as f:
        f.write(f'# Nav2 path lengths for {robot} (metres, -1 = no path)\n')
        yaml.safe_dump(matrix, f, sort_keys=True)
    node.get_logger().info(f'wrote {out}')
    node.destroy_node()
    rclpy.shutdown()
