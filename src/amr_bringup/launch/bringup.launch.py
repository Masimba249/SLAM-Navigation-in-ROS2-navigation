"""Multi-robot SLAM + Nav2 fleet of Waveshare UGV Beasts in Gazebo Harmonic.

    ros2 launch amr_bringup bringup.launch.py                 # 3 robots, warehouse
    ros2 launch amr_bringup bringup.launch.py num_robots:=1
    ros2 launch amr_bringup bringup.launch.py explore:=false headless:=true

Per robot (namespace robotN): Gazebo model + bridge, slam_toolbox and Nav2,
plus amr_ekf's EKF odometry (track odometry + IMU), landmark EKF-SLAM and an
evaluator that scores them against Gazebo's ground truth.
Fleet level: map_merger fuses the robots' maps into the shared /map that
every robot plans on, and fleet_explorer hands each robot its own frontier.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Docks on the west side of the warehouse, facing the racks.
WAREHOUSE_POSES = '-5.0,-1.2,0.0; -5.0,0.0,0.0; -5.0,1.2,0.0'
ROBOT_STAGGER = 10.0   # seconds between robots
EKF_ARGS = ('ekf_odom', 'ekf_slam', 'ekf_eval', 'ekf_csv_dir')


def parse_poses(text):
    poses = []
    for item in text.split(';'):
        if item.strip():
            x, y, yaw = (float(v) for v in item.split(','))
            poses.append((x, y, yaw))
    return poses


def fleet(context):
    pkg_bringup = get_package_share_directory('amr_bringup')
    num = int(LaunchConfiguration('num_robots').perform(context))
    poses = parse_poses(LaunchConfiguration('spawn_poses').perform(context))
    if num < 1 or num > len(poses):
        raise RuntimeError(f'num_robots={num} but spawn_poses has {len(poses)} poses')
    robots = [f'robot{i + 1}' for i in range(num)]
    use_sim_time = LaunchConfiguration('use_sim_time')

    actions = []
    for i, (ns, (x, y, yaw)) in enumerate(zip(robots, poses)):
        # Stagger the robots so each one's Nav2 is up before the next starts.
        # Bringing several Nav2 stacks up at once overloads DDS discovery, and
        # Fast DDS then drops lifecycle service replies (a Nav2 stack stalls
        # half-configured).
        actions.append(TimerAction(period=2.0 + ROBOT_STAGGER * i, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_bringup, 'launch', 'robot.launch.py')),
            launch_arguments={
                'namespace': ns, 'x': str(x), 'y': str(y), 'yaw': str(yaw),
                'use_sim_time': use_sim_time,
                **{k: LaunchConfiguration(k) for k in EKF_ARGS},
            }.items())]))

    actions.append(TimerAction(period=4.0, actions=[Node(
        package='amr_fleet',
        executable='map_merger',
        name='map_merger',
        output='screen',
        parameters=[{'use_sim_time': True, 'robots': robots}],
    )]))

    actions.append(TimerAction(period=10.0 + ROBOT_STAGGER * num, actions=[Node(
        package='amr_explore',
        executable='fleet_explorer',
        name='fleet_explorer',
        output='screen',
        parameters=[{'use_sim_time': True, 'robots': robots}],
        condition=IfCondition(LaunchConfiguration('explore')),
    )]))
    return actions


def generate_launch_description():
    pkg_gazebo = get_package_share_directory('amr_gazebo')
    pkg_desc = get_package_share_directory('amr_description')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gazebo, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'headless': LaunchConfiguration('headless'),
        }.items())

    rviz = TimerAction(period=6.0, actions=[Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_desc, 'rviz', 'robot_view.rviz')],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )])

    return LaunchDescription([
        DeclareLaunchArgument('num_robots', default_value='3'),
        DeclareLaunchArgument('world', default_value='warehouse.world'),
        DeclareLaunchArgument('spawn_poses', default_value=WAREHOUSE_POSES,
                              description='"x,y,yaw; x,y,yaw; ..." one per robot'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('explore', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Gazebo server only, no Gazebo GUI'),
        DeclareLaunchArgument('ekf_odom', default_value='true',
                              description='Fuse track odometry + IMU with an EKF'),
        DeclareLaunchArgument('ekf_slam', default_value='true',
                              description='Run landmark EKF-SLAM alongside slam_toolbox'),
        DeclareLaunchArgument('ekf_eval', default_value='true',
                              description='Score the estimators against ground truth (sim)'),
        DeclareLaunchArgument('ekf_csv_dir', default_value='',
                              description='Directory for per-robot pose-error CSVs'),
        gazebo,
        OpaqueFunction(function=fleet),
        rviz,
    ])
