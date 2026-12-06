from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def explorer(context):
    robots = [r.strip() for r in LaunchConfiguration('robots').perform(context).split(',')
              if r.strip()]
    return [Node(
        package='amr_explore',
        executable='fleet_explorer',
        name='fleet_explorer',
        output='screen',
        parameters=[{'use_sim_time': True, 'robots': robots}],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='robot1,robot2,robot3',
                              description='Comma-separated robot namespaces'),
        OpaqueFunction(function=explorer),
    ])
