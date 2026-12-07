"""
localization_error: compare each robot's estimated pose with the Gazebo ground truth.

    /<ns>/ground_truth/odom (true pose, frame map)  ┐
    TF map -> <ns>/base_footprint (SLAM + EKF)      ┴─► pose_error ─► topics + CSV

For every ground-truth sample the estimate is looked up in TF at the SAME time stamp: at
1 m/s a 50 ms mismatch alone would look like a 5 cm error.  TF for a stamp may arrive a
little after the ground truth, so samples wait in a short queue until TF can answer
(or are dropped when older than ``max_wait`` seconds).

Outputs per robot:
  /<ns>/localization_error     geometry_msgs/Vector3Stamped  x=along [m], y=cross [m],
                               z=yaw error [rad]  (true robot frame, see pose_error.py)
  /<ns>/localization_error/xy  std_msgs/Float64  position error [m]
  <log_dir>/loc_error_<ns>_<date>.csv    one row per sample (``rate`` Hz)
and a summary (mean, RMSE, max) in the log every 30 s and at shutdown.

ROS parameters: robots, global_frame, rate [Hz], max_wait [s], log_dir ('none' = no CSV).
Evaluation only: never used by SLAM / Nav2.
"""
from collections import deque
import csv
from datetime import datetime
import math
import os

from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64
import tf2_ros

from .pose_error import ErrorStats, pose_error, yaw_from_quaternion

CSV_HEADER = ['t', 'x_true', 'y_true', 'yaw_true', 'x_est', 'y_est', 'yaw_est',
              'e_xy', 'e_along', 'e_cross', 'e_yaw']


class RobotTracker:
    """Queue, publishers, CSV file and statistics of one robot."""

    def __init__(self, node: Node, ns: str, log_dir: str):
        self.ns = ns
        self.queue = deque(maxlen=200)              # (Time, (x, y, yaw)) ground-truth samples
        self.last_t = None                          # stamp of the last evaluated sample
        self.stats_xy, self.stats_yaw = ErrorStats(), ErrorStats()
        self.pub_vec = node.create_publisher(Vector3Stamped, f'/{ns}/localization_error', 10)
        self.pub_xy = node.create_publisher(Float64, f'/{ns}/localization_error/xy', 10)
        self.csv = None
        if log_dir:
            os.makedirs(log_dir, exist_ok=True)
            path = os.path.join(
                log_dir, f'loc_error_{ns}_{datetime.now():%Y%m%d_%H%M%S}.csv')
            self.file = open(path, 'w', newline='')
            self.csv = csv.writer(self.file)
            self.csv.writerow(CSV_HEADER)
            node.get_logger().info(f'[{ns}] writing {path}')

    def summary(self) -> str:
        return (f'[{self.ns}] n={self.stats_xy.n}  e_xy mean={self.stats_xy.mean:.3f} '
                f'rmse={self.stats_xy.rmse:.3f} max={self.stats_xy.max:.3f} m  |  '
                f'e_yaw rmse={math.degrees(self.stats_yaw.rmse):.2f} '
                f'max={math.degrees(self.stats_yaw.max):.2f} deg')


class LocalizationError(Node):

    def __init__(self):
        super().__init__('localization_error')
        robots = list(self.declare_parameter('robots', ['heavy', 'agile']).value)
        self.frame = self.declare_parameter('global_frame', 'map').value
        self.period = 1.0 / float(self.declare_parameter('rate', 10.0).value)
        self.max_wait = float(self.declare_parameter('max_wait', 0.5).value)
        log_dir = str(self.declare_parameter('log_dir', '~/campus_delivery_logs').value)
        log_dir = '' if log_dir.lower() in ('', 'none', 'false') else os.path.expanduser(log_dir)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.trackers = {}
        for ns in robots:
            self.trackers[ns] = RobotTracker(self, ns, log_dir)
            self.create_subscription(
                Odometry, f'/{ns}/ground_truth/odom',
                lambda msg, ns=ns: self._on_truth(ns, msg), 50)
        self.create_timer(0.02, self._process)
        self.create_timer(30.0, self._log_summary)

    def _on_truth(self, ns: str, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.trackers[ns].queue.append(
            (Time.from_msg(msg.header.stamp), (p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))))

    def _process(self):
        now = self.get_clock().now()
        for tr in self.trackers.values():
            while tr.queue:
                t, truth = tr.queue[0]
                # down-sample to ``rate``: skip samples closer than one period to the last one
                if tr.last_t is not None and (t - tr.last_t).nanoseconds * 1e-9 < self.period:
                    tr.queue.popleft()
                    continue
                try:
                    tf = self.tf_buffer.lookup_transform(
                        self.frame, f'{tr.ns}/base_footprint', t)
                except tf2_ros.TransformException:
                    if (now - t).nanoseconds * 1e-9 < self.max_wait:
                        break                       # TF for this stamp not here yet: wait
                    tr.queue.popleft()              # too old / never coming: drop
                    continue
                tr.queue.popleft()
                tr.last_t = t
                tp, tq = tf.transform.translation, tf.transform.rotation
                est = (tp.x, tp.y, yaw_from_quaternion(tq.x, tq.y, tq.z, tq.w))
                self._record(tr, t, truth, est)

    def _record(self, tr: RobotTracker, t: Time, truth, est):
        e = pose_error(est, truth)
        tr.stats_xy.add(e.xy)
        tr.stats_yaw.add(e.yaw)
        vec = Vector3Stamped()
        vec.header.stamp, vec.header.frame_id = t.to_msg(), f'{tr.ns}/base_footprint'
        vec.vector.x, vec.vector.y, vec.vector.z = e.along, e.cross, e.yaw
        tr.pub_vec.publish(vec)
        tr.pub_xy.publish(Float64(data=e.xy))
        if tr.csv is not None:
            tr.csv.writerow([f'{t.nanoseconds * 1e-9:.3f}', *(f'{v:.4f}' for v in truth),
                             *(f'{v:.4f}' for v in est),
                             *(f'{v:.4f}' for v in (e.xy, e.along, e.cross, e.yaw))])

    def _log_summary(self):
        for tr in self.trackers.values():
            if tr.csv is not None:
                tr.file.flush()
            if tr.stats_xy.n:
                self.get_logger().info(tr.summary())

    def close(self):
        for tr in self.trackers.values():
            print(tr.summary(), flush=True)
            if tr.csv is not None:
                tr.file.close()


def main():
    rclpy.init()
    node = LocalizationError()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
