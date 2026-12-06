"""Fleet map server: fuses every robot's SLAM map into the shared /map.

Subscribes /<ns>/map for each robot (frame <ns>/map), places each map in the
fleet frame using TF (map -> <ns>/map, the robot's dock pose), merges them
and publishes the result on /map. Every robot's Nav2 global costmap plans on
that shared map, so what one robot maps - a new rack, a blocked aisle - is in
every robot's plans on the next merge.
"""
import math

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from amr_fleet.merge import GridLayer, compose, merge


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MapMerger(Node):
    def __init__(self):
        super().__init__('map_merger')
        self.declare_parameter('robots', ['robot1', 'robot2', 'robot3'])
        self.declare_parameter('fleet_frame', 'map')
        self.declare_parameter('merged_topic', '/map')
        self.declare_parameter('publish_period', 1.0)

        self.robots = list(self.get_parameter('robots').value)
        self.fleet_frame = self.get_parameter('fleet_frame').value

        latched = QoSProfile(depth=1)
        latched.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        latched.reliability = QoSReliabilityPolicy.RELIABLE

        self.maps = {}
        for ns in self.robots:
            self.create_subscription(
                OccupancyGrid, f'/{ns}/map',
                lambda msg, ns=ns: self.maps.__setitem__(ns, msg), latched)

        self.pub = self.create_publisher(
            OccupancyGrid, self.get_parameter('merged_topic').value, latched)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(self.get_parameter('publish_period').value, self.publish_merged)
        self.get_logger().info(f'Merging maps of {", ".join(self.robots)} into '
                               f'{self.get_parameter("merged_topic").value}')

    def _layer(self, ns, grid):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.fleet_frame, grid.header.frame_id, Time(),
                timeout=Duration(seconds=0.0))
        except TransformException:
            return None
        t = tf.transform
        fleet_from_map = (t.translation.x, t.translation.y, yaw_of(t.rotation))
        o = grid.info.origin
        map_from_cell0 = (o.position.x, o.position.y, yaw_of(o.orientation))
        data = np.asarray(grid.data, dtype=np.int8).reshape(grid.info.height, grid.info.width)
        return GridLayer(data, grid.info.resolution, compose(fleet_from_map, map_from_cell0))

    def publish_merged(self):
        layers = [l for l in (self._layer(ns, g) for ns, g in self.maps.items()) if l]
        merged = merge(layers)
        if merged is None:
            return
        msg = OccupancyGrid()
        msg.header.frame_id = self.fleet_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = merged.resolution
        msg.info.height, msg.info.width = merged.data.shape
        msg.info.origin.position.x, msg.info.origin.position.y = merged.origin
        msg.info.origin.orientation.w = 1.0
        msg.data = merged.data.ravel().tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = MapMerger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                          # Ctrl+C / launch shutdown
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
