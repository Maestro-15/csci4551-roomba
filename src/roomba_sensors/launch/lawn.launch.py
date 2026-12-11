"""ROSbot XL on the fenced lawn (grass_sim) with SLAM, Nav2 and RViz.

    ros2 launch roomba_sensors lawn.launch.py
    ros2 launch roomba_sensors lawn.launch.py z:=0.5 gui:=False show_rviz:=False slam:=False nav:=False
"""
import os
import platform

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource, PythonLaunchDescriptionSource)
from launch.substitutions import LaunchConfiguration, NotSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('roomba_sensors')
    lawn_world = os.path.join(
        get_package_share_directory('grass_sim'),
        'worlds', 'lawn_world', 'lawn_world_fence.sdf')
    robot_sim = os.path.join(
        get_package_share_directory('rosbot_gazebo'), 'launch', 'simulation.yaml')
    slam_launch = os.path.join(
        get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
    nav_launch = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')

    # added stuff for running on my mac
    on_mac = platform.system() == 'Darwin'
    gui = LaunchConfiguration('gui')
    server_headless = 'True' if on_mac else NotSubstitution(gui)

    return LaunchDescription([
        DeclareLaunchArgument('show_rviz', default_value='True'),
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),  # keep Gazebo off the Wi-Fi
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        DeclareLaunchArgument('slam', default_value='True'),
        DeclareLaunchArgument('nav', default_value='True'),
        DeclareLaunchArgument('gui', default_value='True'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        # Make base_link 0.1 m above the ground
        DeclareLaunchArgument('z', default_value='0.4'),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(robot_sim),
            launch_arguments={
                'robot_model': 'rosbot_xl',
                'configuration': 'autonomy',      # LiDAR + depth camera
                'gz_world': lawn_world,
                'gz_headless_mode': server_headless,
                'x': LaunchConfiguration('x'),
                'y': LaunchConfiguration('y'),
                'z': LaunchConfiguration('z'),
                'rviz': 'False',                  # disable default
            }.items(),
        ),
        ExecuteProcess(
            cmd=['gz', 'sim', '-g'],
            condition=IfCondition(gui) if on_mac else IfCondition('False'),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={
                'slam_params_file': os.path.join(share, 'config', 'my_slam.yaml'),
                'use_sim_time': 'true',
            }.items(),
            condition=IfCondition(LaunchConfiguration('slam')),
        ),
        # navigation_launch
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav_launch),
            launch_arguments={
                'params_file': os.path.join(share, 'config', 'nav2_params.yaml'),
                'use_sim_time': 'true',
            }.items(),
            condition=IfCondition(LaunchConfiguration('nav')),
        ),
        Node(
            package='rviz2', executable='rviz2', name='lawn_rviz',
            arguments=['-d', os.path.join(share, 'config', 'lawn.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('show_rviz')),
        ),
        Node(
            package='roomba_sensors', executable='scan_filter', name='scan_filter',
            parameters=[{'use_sim_time': True}],
        ),
    ])
