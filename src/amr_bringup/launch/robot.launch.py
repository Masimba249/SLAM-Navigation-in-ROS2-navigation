"""One UGV Beast of the fleet: description, spawn, bridge, SLAM and Nav2.

Everything is namespaced under `namespace` (topics /robot1/scan, ...) and TF
frames are prefixed with it (robot1/odom, robot1/base_footprint, ...), on the
shared global /tf.

The robot's SLAM map frame <ns>/map is anchored in the fleet frame `map` at
the robot's spawn pose: in a real fleet that is the known dock position, and
it is what lets map_merger put every robot's map into one frame.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def gz_partition():
    """Gazebo transport partition for this launch.

    Gazebo's transport ignores ROS_DOMAIN_ID: two simulations on one machine
    share topics like /robot1/cmd_vel and drive each other's robots. Tie the
    partition to the ROS domain (unless GZ_PARTITION is already set) so each
    ROS domain gets its own Gazebo.
    """
    return os.environ.get('GZ_PARTITION') or f"amr_fleet_{os.environ.get('ROS_DOMAIN_ID', '0')}"


def robot(context):
    pkg_desc = get_package_share_directory('amr_description')
    pkg_slam = get_package_share_directory('amr_slam')
    pkg_nav = get_package_share_directory('amr_navigation')

    # Resolve the arguments now. Launch configurations are global: when this
    # file is included once per robot, a LaunchConfiguration read later (in
    # the delayed SLAM / Nav2 timers below) would see the LAST robot's values.
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    ns, x, y, yaw = arg('namespace'), arg('x'), arg('y'), arg('yaw')
    use_sim_time = arg('use_sim_time')                  # for included launch files
    sim_time = use_sim_time.lower() in ('true', '1')    # for node parameters
    run_slam, run_nav2 = arg('slam'), arg('nav2')

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(pkg_desc, 'urdf', 'robot.urdf.xacro'),
                 f' ns:={ns}']),
        value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=ns,
        parameters=[{
            'use_sim_time': sim_time,
            'robot_description': robot_description,
            'frame_prefix': f'{ns}/',
        }],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', ns, '-topic', f'/{ns}/robot_description',
                   '-x', x, '-y', y, '-z', '0.01', '-Y', yaw],
        output='screen',
    )

    # Gazebo <-> ROS for this robot. The TrackedVehicle's odom -> base TF goes
    # out on a per-robot gz topic and joins the shared /tf here.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        namespace=ns,
        arguments=[
            f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            f'/{ns}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            f'/{ns}/tf_gz@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ],
        remappings=[(f'/{ns}/tf_gz', '/tf')],
        parameters=[{'use_sim_time': sim_time}],
        output='screen',
    )

    map_anchor = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_anchor',
        namespace=ns,
        arguments=['--x', x, '--y', y, '--yaw', yaw,
                   '--frame-id', 'map', '--child-frame-id', f'{ns}/map'],
        parameters=[{'use_sim_time': sim_time}],
    )

    slam = TimerAction(period=3.0, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_slam, 'launch', 'slam.launch.py')),
        launch_arguments={'namespace': ns, 'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(run_slam),
    )])

    nav2 = TimerAction(period=6.0, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_nav, 'launch', 'navigation.launch.py')),
        launch_arguments={'namespace': ns, 'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(run_nav2),
    )])

    return [robot_state_publisher, spawn, bridge, map_anchor, slam, nav2]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot1'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('slam', default_value='true'),
        DeclareLaunchArgument('nav2', default_value='true'),
        SetEnvironmentVariable('GZ_PARTITION', gz_partition()),
        OpaqueFunction(function=robot),
    ])
