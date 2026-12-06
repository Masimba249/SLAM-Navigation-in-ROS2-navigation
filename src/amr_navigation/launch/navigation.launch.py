"""Nav2 for one robot of the fleet, in its own namespace.

Mirrors nav2_bringup's navigation_launch.py with one deliberate difference:
TF is NOT remapped into the namespace. The fleet shares the global /tf with
per-robot frame prefixes (robot1/odom, robot2/base_footprint, ...), which is
what lets the merged map, RViz and the fleet explorer see every robot at once.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from nav2_common.launch import ReplaceString, RewrittenYaml


def generate_launch_description():
    pkg_amr_navigation = get_package_share_directory('amr_navigation')

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')

    # One params file for every robot: fill in the namespace, then nest the
    # whole file under it so it matches /<ns>/controller_server etc.
    params = ReplaceString(
        source_file=params_file,
        replacements={'<robot_namespace>': namespace})
    params = RewrittenYaml(
        source_file=params,
        root_key=namespace,
        param_rewrites={'use_sim_time': use_sim_time},
        convert_types=True)

    lifecycle_nodes = ['controller_server', 'smoother_server', 'planner_server',
                       'behavior_server', 'bt_navigator', 'waypoint_follower',
                       'velocity_smoother']

    def nav2_node(package, executable, remappings=()):
        return Node(package=package, executable=executable, name=executable,
                    output='screen', parameters=[params],
                    remappings=list(remappings))

    nav2 = GroupAction([
        PushRosNamespace(namespace),
        nav2_node('nav2_controller', 'controller_server',
                  [('cmd_vel', 'cmd_vel_nav')]),
        nav2_node('nav2_smoother', 'smoother_server'),
        nav2_node('nav2_planner', 'planner_server'),
        nav2_node('nav2_behaviors', 'behavior_server'),
        nav2_node('nav2_bt_navigator', 'bt_navigator'),
        nav2_node('nav2_waypoint_follower', 'waypoint_follower'),
        nav2_node('nav2_velocity_smoother', 'velocity_smoother',
                  [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'autostart': True,
                         'node_names': lifecycle_nodes}]),
    ])

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot1'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_amr_navigation, 'config', 'nav2_params.yaml')),
        nav2,
    ])
