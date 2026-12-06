"""Gazebo Harmonic world plus the /clock bridge.

Robots are spawned separately (amr_bringup/launch/robot.launch.py), each with
its own namespaced bridge, so this launch file is robot-agnostic.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def gz_partition():
    """Gazebo transport partition for this launch.

    Gazebo's transport ignores ROS_DOMAIN_ID: two simulations on one machine
    share topics like /robot1/cmd_vel and drive each other's robots. Tie the
    partition to the ROS domain (unless GZ_PARTITION is already set) so each
    ROS domain gets its own Gazebo.
    """
    return os.environ.get('GZ_PARTITION') or f"amr_fleet_{os.environ.get('ROS_DOMAIN_ID', '0')}"


def generate_launch_description():
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_amr_gazebo = get_package_share_directory('amr_gazebo')
    pkg_amr_description = get_package_share_directory('amr_description')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')

    # The URDF's package://amr_description/... mesh URIs become
    # model://amr_description/... in Gazebo; resolve them from share/.
    resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg_amr_description))

    world_path = PathJoinSubstitution([pkg_amr_gazebo, 'worlds', world])
    gz_sim_launch = os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={'gz_args': ['-r ', world_path]}.items(),
        condition=UnlessCondition(headless),
    )
    # -s: server only, no GUI window (sensors still render offscreen)
    gz_sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={'gz_args': ['-r -s ', world_path]}.items(),
        condition=IfCondition(headless),
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='warehouse.world',
                              description='World file in amr_gazebo/worlds'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run the Gazebo server without its GUI'),
        SetEnvironmentVariable('GZ_PARTITION', gz_partition()),
        resource_path,
        gz_sim,
        gz_sim_headless,
        clock_bridge,
    ])
