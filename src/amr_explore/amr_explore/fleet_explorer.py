"""Fleet exploration coordinator.

One central node plays the fleet orchestrator: it finds frontiers on the
merged fleet map (/map) and hands each idle robot its own frontier through
that robot's Nav2 (/<ns>/navigate_to_pose). A frontier another robot is
already heading for is off limits, so the robots fan out across the site
instead of all exploring the same aisle. Works for any number of robots,
including one.
"""
import math

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from amr_explore.frontiers import assign_all, find_frontiers

STATUS = {GoalStatus.STATUS_SUCCEEDED: 'reached', GoalStatus.STATUS_ABORTED: 'aborted',
          GoalStatus.STATUS_CANCELED: 'canceled'}


class Robot:
    def __init__(self, node, ns):
        self.ns = ns
        self.client = ActionClient(node, NavigateToPose, f'/{ns}/navigate_to_pose')
        self.goal = None              # (x, y) while busy
        self.handle = None
        self.started = 0.0           # sim time (s) the goal was sent

    @property
    def busy(self):
        return self.goal is not None


class FleetExplorer(Node):
    def __init__(self):
        super().__init__('fleet_explorer')
        self.declare_parameter('robots', ['robot1', 'robot2', 'robot3'])
        self.declare_parameter('fleet_frame', 'map')
        self.declare_parameter('goal_timeout', 60.0)
        self.declare_parameter('claim_radius', 1.0)
        # slam_toolbox updates every 2 s and the merge every 1 s, so a map
        # that looks fully explored on one tick may just be stale.
        self.declare_parameter('idle_ticks_before_done', 10)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.fleet_frame = g('fleet_frame')
        self.goal_timeout = g('goal_timeout')
        self.claim_radius = g('claim_radius')
        self.idle_ticks_before_done = g('idle_ticks_before_done')

        self.robots = {ns: Robot(self, ns) for ns in g('robots')}
        self.attempted = []           # every goal the fleet has tried
        self.idle_ticks = 0
        self.map = None

        qos = QoSProfile(depth=1)
        qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        qos.reliability = QoSReliabilityPolicy.RELIABLE
        self.create_subscription(OccupancyGrid, '/map', self._on_map, qos)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(1.0, self.tick)
        self.get_logger().info(f'Coordinating exploration for {", ".join(self.robots)}')

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_map(self, msg):
        self.map = msg

    def robot_xy(self, ns):
        try:
            t = self.tf_buffer.lookup_transform(
                self.fleet_frame, f'{ns}/base_footprint', Time(),
                timeout=Duration(seconds=0.0)).transform.translation
            return (t.x, t.y)
        except TransformException:
            return None

    def tick(self):
        if self.map is None:
            return
        # Simulated time: under load Gazebo runs slower than real time, and a
        # wall-clock timeout would cancel goals the robot is still driving to.
        now = self.now_s()
        for r in self.robots.values():
            if r.busy and r.handle is not None and now - r.started > self.goal_timeout:
                self.get_logger().info(f'{r.ns}: goal timed out, cancelling')
                r.handle.cancel_goal_async()
                r.handle = None       # result callback frees the robot

        info = self.map.info
        data = np.asarray(self.map.data, dtype=np.int8).reshape(info.height, info.width)
        frontiers = find_frontiers(data, info.resolution,
                                   (info.origin.position.x, info.origin.position.y))

        idle = {}
        for ns, r in self.robots.items():
            if r.busy or not r.client.server_is_ready():
                continue
            xy = self.robot_xy(ns)
            if xy is not None:
                idle[ns] = xy

        claimed = [r.goal for r in self.robots.values() if r.busy]
        goals = assign_all(idle, frontiers, info.resolution, claimed, self.attempted,
                           claim_radius=self.claim_radius)
        for ns, f in goals.items():
            self.send_goal(self.robots[ns], f.x, f.y)

        if goals or any(r.busy for r in self.robots.values()):
            self.idle_ticks = 0
            return
        if len(idle) < len(self.robots):
            return                    # some robot's Nav2 is not up yet
        self.idle_ticks += 1
        self.get_logger().info(f'No frontier left for any robot '
                               f'({self.idle_ticks}/{self.idle_ticks_before_done})')
        if self.idle_ticks >= self.idle_ticks_before_done:
            self.get_logger().info('Exploration complete: fleet map fully covered.')
            self.timer.cancel()

    def send_goal(self, robot, x, y):
        pose = PoseStamped()
        pose.header.frame_id = self.fleet_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        # Face the frontier from where the robot is now.
        rx, ry = self.robot_xy(robot.ns) or (x, y)
        yaw = math.atan2(y - ry, x - rx)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        robot.goal = (x, y)
        robot.started = self.now_s()
        self.attempted.append((x, y))
        self.get_logger().info(f'{robot.ns}: heading to frontier ({x:.2f}, {y:.2f})')
        goal = NavigateToPose.Goal()
        goal.pose = pose
        robot.client.send_goal_async(goal).add_done_callback(
            lambda fut, r=robot: self._on_accepted(r, fut))

    def _on_accepted(self, robot, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().info(f'{robot.ns}: goal rejected')
            robot.goal = None
            return
        robot.handle = handle
        handle.get_result_async().add_done_callback(
            lambda fut, r=robot: self._on_result(r, fut))

    def _on_result(self, robot, future):
        status = future.result().status
        self.get_logger().info(f'{robot.ns}: frontier {STATUS.get(status, status)}')
        robot.goal = None
        robot.handle = None


def main():
    rclpy.init()
    node = FleetExplorer()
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
