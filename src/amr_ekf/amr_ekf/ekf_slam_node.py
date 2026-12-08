"""EKF-SLAM node: maps the warehouse columns and localizes against them.

Runs alongside slam_toolbox (which stays the map Nav2 plans on). Prediction
comes from the robot's odometry, updates from the columns seen in the LiDAR
scan. Estimates are in the robot's SLAM frame <ns>/map: the frame starts at
the robot's first odometry pose, exactly like slam_toolbox's, so the two can
be compared directly (see evaluator_node).

Subscribes (in the robot's namespace)
    odom   nav_msgs/Odometry       prediction input (pose increments)
    scan   sensor_msgs/LaserScan   column detections -> updates
Publishes
    ekf_slam/pose       geometry_msgs/PoseWithCovarianceStamped
    ekf_slam/path       nav_msgs/Path
    ekf_slam/landmarks  visualization_msgs/MarkerArray (columns + 3-sigma ellipses)
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from amr_ekf.ekf_slam_core import EKFSLAM, wrap
from amr_ekf.landmarks import extract_poles


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class EkfSlamNode(Node):
    def __init__(self):
        super().__init__('ekf_slam')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('pole_radius', 0.25)
        self.declare_parameter('max_landmark_range', 6.0)
        self.declare_parameter('range_std', 0.03)
        self.declare_parameter('bearing_std_deg', 1.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.map_frame, self.base_frame = g('map_frame'), g('base_frame')
        self.pole_radius = g('pole_radius')
        self.max_range = g('max_landmark_range')

        self.slam = EKFSLAM(range_std=g('range_std'),
                            bearing_std=math.radians(g('bearing_std_deg')))
        self.odom = None              # latest odometry pose (x, y, theta)
        self.last_odom = None         # odometry pose at the last prediction
        self.lidar = None             # lidar pose in the base frame (x, y, yaw)
        self.stats = {'scans': 0, 'associated': 0, 'nis': []}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, 'odom', self.on_odom, 20)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 5)
        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, 'ekf_slam/pose', 10)
        self.pub_path = self.create_publisher(Path, 'ekf_slam/path', 1)
        self.pub_marks = self.create_publisher(MarkerArray, 'ekf_slam/landmarks', 1)
        self.path = Path()
        self.path.header.frame_id = self.map_frame
        self.create_timer(1.0, self.publish_landmarks)
        self.create_timer(15.0, self.report)

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))

    def lidar_pose(self, frame):
        if self.lidar is None:
            try:
                t = self.tf_buffer.lookup_transform(self.base_frame, frame, Time(),
                                                    timeout=Duration(seconds=0.0)).transform
                self.lidar = (t.translation.x, t.translation.y, yaw_of(t.rotation))
            except TransformException:
                return None
        return self.lidar

    def on_scan(self, scan):
        if self.odom is None or self.lidar_pose(scan.header.frame_id) is None:
            return
        if self.last_odom is None:
            # The SLAM frame starts where odometry starts.
            self.slam.mu[:3] = self.odom
            self.last_odom = self.odom

        # Odometry increment since the last scan, in the previous robot frame.
        (x0, y0, t0), (x1, y1, t1) = self.last_odom, self.odom
        c, s = math.cos(t0), math.sin(t0)
        u = (c * (x1 - x0) + s * (y1 - y0), -s * (x1 - x0) + c * (y1 - y0), wrap(t1 - t0))
        self.last_odom = self.odom
        self.slam.predict(u)

        # Column detections, moved from the lidar frame to the robot frame.
        lx, ly, lyaw = self.lidar
        obs = []
        for r, b in extract_poles(scan.ranges, scan.angle_min, scan.angle_increment,
                                  pole_radius=self.pole_radius, max_range=self.max_range):
            px, py = lx + r * math.cos(lyaw + b), ly + r * math.sin(lyaw + b)
            obs.append((math.hypot(px, py), math.atan2(py, px)))
        t = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        st = self.slam.update(obs, t=t)
        self.stats['scans'] += 1
        self.stats['associated'] += st.associated
        self.stats['nis'] += st.nis
        for j in range(self.slam.num_landmarks - st.new_landmarks, self.slam.num_landmarks):
            mx, my = self.slam.landmark(j)
            self.get_logger().info(f'New column landmark #{j + 1} at ({mx:.2f}, {my:.2f}) '
                                   f'in {self.map_frame}')
        self.publish_pose(scan.header.stamp)

    def publish_pose(self, stamp):
        x, y, th = self.slam.mu[:3]
        P = self.slam.pose_cov()
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z = math.sin(th / 2.0)
        msg.pose.pose.orientation.w = math.cos(th / 2.0)
        cov = [0.0] * 36
        for i, a in enumerate((0, 1, 5)):
            for j, b in enumerate((0, 1, 5)):
                cov[a * 6 + b] = float(P[i, j])
        msg.pose.covariance = cov
        self.pub_pose.publish(msg)

        last = self.path.poses[-1].pose.position if self.path.poses else None
        if last is None or math.hypot(x - last.x, y - last.y) > 0.05:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose = msg.pose.pose
            self.path.poses.append(ps)
            self.path.header.stamp = stamp
            self.pub_path.publish(self.path)

    def publish_landmarks(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for j in range(self.slam.num_landmarks):
            mx, my = self.slam.landmark(j)
            col = Marker()
            col.header.frame_id, col.header.stamp = self.map_frame, stamp
            col.ns, col.id, col.type, col.action = 'columns', j, Marker.CYLINDER, Marker.ADD
            col.pose.position.x, col.pose.position.y, col.pose.position.z = float(mx), float(my), 0.5
            col.pose.orientation.w = 1.0
            col.scale.x = col.scale.y = 2 * self.pole_radius
            col.scale.z = 1.0
            col.color.r, col.color.g, col.color.b, col.color.a = 0.95, 0.7, 0.1, 0.8
            arr.markers.append(col)

            # 3-sigma uncertainty ellipse of the landmark estimate.
            vals, vecs = np.linalg.eigh(self.slam.landmark_cov(j))
            ell = Marker()
            ell.header = col.header
            ell.ns, ell.id, ell.type, ell.action = 'uncertainty', j, Marker.CYLINDER, Marker.ADD
            ell.pose.position.x, ell.pose.position.y, ell.pose.position.z = float(mx), float(my), 1.05
            yaw = math.atan2(vecs[1, 1], vecs[0, 1])
            ell.pose.orientation.z, ell.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            ell.scale.y = max(6.0 * math.sqrt(max(vals[0], 0.0)), 0.02)
            ell.scale.x = max(6.0 * math.sqrt(max(vals[1], 0.0)), 0.02)
            ell.scale.z = 0.02
            ell.color.r, ell.color.g, ell.color.b, ell.color.a = 1.0, 0.2, 0.2, 0.6
            arr.markers.append(ell)
        self.pub_marks.publish(arr)

    def report(self):
        s = self.stats
        nis = f'{np.mean(s["nis"]):.2f}' if s['nis'] else 'n/a'
        self.get_logger().info(
            f'{self.slam.num_landmarks} columns mapped | last 15 s: {s["scans"]} scans, '
            f'{s["associated"]} column observations, mean NIS {nis} (consistent ~ 2)')
        self.stats = {'scans': 0, 'associated': 0, 'nis': []}


def main():
    rclpy.init()
    node = EkfSlamNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
