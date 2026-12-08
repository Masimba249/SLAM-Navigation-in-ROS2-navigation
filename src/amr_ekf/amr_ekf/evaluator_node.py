"""Scores the robot's pose estimators against Gazebo's ground truth.

Simulation only: a real robot has no ground_truth topic. Every second it
compares, in the robot's SLAM frame <ns>/map:

    drive odometry   odom_drive          (belt-speed dead reckoning)
    EKF odometry     odom                (track odometry + gyro, amr_ekf)
    EKF-SLAM         ekf_slam/pose       (column landmarks, amr_ekf)
    slam_toolbox     TF <ns>/map -> <ns>/base_footprint

and logs RMSE of position and heading. For the two EKFs it also logs NEES,
the normalized estimation error squared e^T P^-1 e of (x, y, theta): for a
consistent filter its mean is ~3. Much larger means the filter is
overconfident - the typical failure of EKF linearization.

Optional: csv_path writes every sample for plotting.
"""
import bisect
import math
from collections import defaultdict

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def cov3(c):
    idx = (0, 1, 5)
    return np.array([[c[a * 6 + b] for b in idx] for a in idx])


class Evaluator(Node):
    def __init__(self):
        super().__init__('ekf_evaluator')
        self.declare_parameter('robot', 'robot1')
        self.declare_parameter('fleet_frame', 'map')
        self.declare_parameter('report_period', 15.0)
        self.declare_parameter('csv_path', '')
        # False when ekf_odom is not running: then `odom` IS the drive odometry.
        self.declare_parameter('ekf_odom', True)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.ns = g('robot')
        self.fleet_frame = g('fleet_frame')
        self.csv = open(g('csv_path'), 'w') if g('csv_path') else None
        if self.csv:
            self.csv.write('t,source,ex,ey,eyaw,nees\n')

        self.truth_t, self.truth = [], []      # world-frame ground truth, by time
        self.latest = {}                       # source -> (t, x, y, yaw, cov3 or None)
        self.errors = defaultdict(list)        # source -> [(ex, ey, eyaw, nees)]

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, 50)
        if g('ekf_odom'):
            self.create_subscription(Odometry, 'odom_drive',
                                     lambda m: self.on_odom('drive odometry', m), 20)
            self.create_subscription(Odometry, 'odom',
                                     lambda m: self.on_odom('EKF odometry', m), 20)
        else:
            self.create_subscription(Odometry, 'odom',
                                     lambda m: self.on_odom('drive odometry', m), 20)
        self.create_subscription(PoseWithCovarianceStamped, 'ekf_slam/pose', self.on_ekf_slam, 10)
        self.create_timer(1.0, self.sample)
        self.create_timer(g('report_period'), self.report)

    def on_truth(self, msg):
        p = msg.pose.pose
        t = stamp_s(msg.header.stamp)
        if self.truth_t and t <= self.truth_t[-1]:
            return
        self.truth_t.append(t)
        self.truth.append((p.position.x, p.position.y, yaw_of(p.orientation)))
        if len(self.truth_t) > 3000:                 # ~1 min at 50 Hz
            del self.truth_t[:1000], self.truth[:1000]

    def on_odom(self, source, msg):
        p = msg.pose.pose
        self.latest[source] = (stamp_s(msg.header.stamp), p.position.x, p.position.y,
                               yaw_of(p.orientation), cov3(msg.pose.covariance))

    def on_ekf_slam(self, msg):
        p = msg.pose.pose
        self.latest['EKF-SLAM'] = (stamp_s(msg.header.stamp), p.position.x, p.position.y,
                                   yaw_of(p.orientation), cov3(msg.pose.covariance))

    def truth_at(self, t):
        """Ground truth at time t, in the robot's SLAM frame <ns>/map."""
        if not self.truth_t:
            return None
        i = bisect.bisect_left(self.truth_t, t)
        i = min(range(max(i - 1, 0), min(i + 1, len(self.truth_t))),
                key=lambda k: abs(self.truth_t[k] - t))
        if abs(self.truth_t[i] - t) > 0.1:
            return None
        try:
            a = self.tf_buffer.lookup_transform(self.fleet_frame, f'{self.ns}/map', Time(),
                                                timeout=Duration(seconds=0.0)).transform
        except TransformException:
            return None
        ax, ay, ath = a.translation.x, a.translation.y, yaw_of(a.rotation)
        wx, wy, wth = self.truth[i]
        c, s = math.cos(ath), math.sin(ath)
        dx, dy = wx - ax, wy - ay
        return (c * dx + s * dy, -s * dx + c * dy, wrap(wth - ath))

    def sample(self):
        try:
            tf = self.tf_buffer.lookup_transform(f'{self.ns}/map', f'{self.ns}/base_footprint',
                                                 Time(), timeout=Duration(seconds=0.0))
            tr = tf.transform
            self.latest['slam_toolbox'] = (stamp_s(tf.header.stamp), tr.translation.x,
                                           tr.translation.y, yaw_of(tr.rotation), None)
        except TransformException:
            pass
        for source, (t, x, y, yaw, P) in self.latest.items():
            truth = self.truth_at(t)
            if truth is None:
                continue
            e = np.array([x - truth[0], y - truth[1], wrap(yaw - truth[2])])
            nees = math.nan
            if P is not None and np.all(np.isfinite(P)):
                try:
                    nees = float(e @ np.linalg.solve(P, e))
                except np.linalg.LinAlgError:
                    pass
            self.errors[source].append((*e, nees))
            if self.csv:
                self.csv.write(f'{t:.3f},{source},{e[0]:.4f},{e[1]:.4f},{e[2]:.4f},{nees:.3f}\n')

    def report(self):
        if not self.errors:
            self.get_logger().info('No ground truth / estimates yet')
            return
        lines = [f'{self.ns} pose error vs ground truth (all samples so far):',
                 f'  {"estimator":<15} {"n":>5} {"pos RMSE":>9} {"pos max":>8} '
                 f'{"yaw RMSE":>9} {"mean NEES":>10}']
        for source in ('drive odometry', 'EKF odometry', 'EKF-SLAM', 'slam_toolbox'):
            e = np.array(self.errors.get(source, []))
            if not len(e):
                continue
            pos = np.hypot(e[:, 0], e[:, 1])
            nees = e[:, 3][np.isfinite(e[:, 3])]
            lines.append(f'  {source:<15} {len(e):>5} {math.sqrt(np.mean(pos ** 2)):>8.3f}m '
                         f'{pos.max():>7.3f}m {math.degrees(math.sqrt(np.mean(e[:, 2] ** 2))):>8.2f}° '
                         f'{(f"{nees.mean():.2f}" if len(nees) else "-"):>10}')
        self.get_logger().info('\n'.join(lines))
        if self.csv:
            self.csv.flush()

    def destroy_node(self):
        if self.csv:
            self.csv.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = Evaluator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.report()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
