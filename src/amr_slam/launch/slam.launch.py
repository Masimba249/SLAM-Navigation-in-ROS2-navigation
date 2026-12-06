"""slam_toolbox (online async) for one robot of the fleet.

Each robot builds its own map, /<ns>/map in frame <ns>/map, from its own
scan. amr_fleet's map_merger fuses the robots' maps into the shared /map.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg_amr_slam = get_package_share_directory('amr_slam')

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')

    def prefixed(suffix):
        return [namespace, suffix]

    params = RewrittenYaml(
        source_file=os.path.join(pkg_amr_slam, 'config', 'slam_toolbox_params.yaml'),
        root_key=namespace,
        param_rewrites={
            'use_sim_time': use_sim_time,
            'odom_frame': prefixed('/odom'),
            'map_frame': prefixed('/map'),
            'base_frame': prefixed('/base_footprint'),
            'scan_topic': ['/', namespace, '/scan'],
            'map_name': ['/', namespace, '/map'],
        },
        convert_types=True)

    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace=namespace,
        output='screen',
        parameters=[params],
    )

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot1'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        slam_toolbox,
    ])
