"""EKF odometry node: track odometry + IMU gyro -> fused odometry and TF.

Subscribes (in the robot's namespace)
    odom_drive  nav_msgs/Odometry   the tracked drive's odometry (from belt speeds)
    imu         sensor_msgs/Imu     gyro yaw rate
Publishes
    odom        nav_msgs/Odometry   fused estimate, with covariance
    TF          <ns>/odom -> <ns>/base_footprint

With this node running, the drive's own odom TF is not bridged from Gazebo:
the fused estimate is the robot's odometry for SLAM and Nav2.
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from amr_ekf.ekf_odom_core import OdomEKF


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class EkfOdomNode(Node):
    def __init__(self):
        super().__init__('ekf_odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('odom_v_std', 0.02)     # m/s
        self.declare_parameter('odom_w_std', 0.10)     # rad/s: tracks slip when turning
        self.declare_parameter('gyro_w_std', 0.02)     # rad/s
        self.declare_parameter('publish_tf', True)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.odom_frame, self.base_frame = g('odom_frame'), g('base_frame')
        self.ekf = OdomEKF(odom_v_std=g('odom_v_std'), odom_w_std=g('odom_w_std'),
                           gyro_w_std=g('gyro_w_std'))
        self.pub = self.create_publisher(Odometry, 'odom', 20)
        self.tf = TransformBroadcaster(self) if g('publish_tf') else None
        self.create_subscription(Odometry, 'odom_drive', self.on_odom, 20)
        self.create_subscription(Imu, 'imu', self.on_imu, 50)
        self.get_logger().info(f'Fusing odom_drive + imu into odom ({self.odom_frame} -> '
                               f'{self.base_frame})')

    def on_imu(self, msg):
        self.ekf.update_gyro(stamp_s(msg.header.stamp), msg.angular_velocity.z)

    def on_odom(self, msg):
        tw = msg.twist.twist
        self.ekf.update_odom(stamp_s(msg.header.stamp), tw.linear.x, tw.angular.z)
        self.publish(msg.header.stamp)

    def publish(self, stamp):
        x, y, th, v, w = self.ekf.s
        P = self.ekf.P
        qz, qw = math.sin(th / 2.0), math.cos(th / 2.0)

        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.base_frame
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = qz, qw
        out.twist.twist.linear.x, out.twist.twist.angular.z = v, w
        pc = [0.0] * 36
        for i, a in enumerate((0, 1, 5)):           # x, y, yaw in the 6x6 layout
            for j, b in enumerate((0, 1, 5)):
                pc[a * 6 + b] = float(P[i, j])
        pc[14] = pc[21] = pc[28] = 1e6              # z, roll, pitch: not estimated
        out.pose.covariance = pc
        tc = [0.0] * 36
        tc[0], tc[35] = float(P[3, 3]), float(P[4, 4])
        tc[7] = tc[14] = tc[21] = tc[28] = 1e6
        out.twist.covariance = tc
        self.pub.publish(out)

        if self.tf:
            t = TransformStamped()
            t.header = out.header
            t.child_frame_id = self.base_frame
            t.transform.translation.x, t.transform.translation.y = x, y
            t.transform.rotation.z, t.transform.rotation.w = qz, qw
            self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = EkfOdomNode()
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
