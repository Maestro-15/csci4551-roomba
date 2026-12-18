"""ROSbot XL on the fenced lawn (grass_sim) with SLAM, Nav2 and RViz.

    ros2 launch roomba_sensors lawn.launch.py
    ros2 launch roomba_sensors lawn.launch.py z:=0.5 gui:=False show_rviz:=False slam:=False nav:=False
    ros2 launch roomba_sensors lawn.launch.py coverage:=False depth_veto:=False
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
from launch.substitutions import LaunchConfiguration, PythonExpression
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
    # rosbot_gazebo only accepts 'True' or 'False' (NotSubstitution gives lowercase 'true')
    server_headless = 'True' if on_mac else PythonExpression(
        ["'False' if '", gui, "'.lower() in ('true', '1') else 'True'"])
    # lab machines over SSH: no GPU access, so --headless-rendering fails. tools/lab/virtual_display.sh
    # sets MOWER_RENDER_ON_DISPLAY and a virtual DISPLAY; run the server only (-s) and render through it.
    gz_world = lawn_world
    if os.environ.get('MOWER_RENDER_ON_DISPLAY') == '1':
        server_headless = 'False'
        gz_world = '-s ' + lawn_world

    return LaunchDescription([
        DeclareLaunchArgument('show_rviz', default_value='True'),
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),  # keep Gazebo off the Wi-Fi
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        DeclareLaunchArgument('slam', default_value='True'),
        DeclareLaunchArgument('nav', default_value='True'),
        DeclareLaunchArgument('coverage', default_value='True'),
        DeclareLaunchArgument('depth_veto', default_value='True'),
        DeclareLaunchArgument('slam_params', default_value=os.path.join(share, 'config', 'my_slam.yaml')),
        DeclareLaunchArgument('nav_params', default_value=os.path.join(share, 'config', 'nav2_params.yaml')),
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
                'gz_world': gz_world,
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
                'slam_params_file': LaunchConfiguration('slam_params'),
                'use_sim_time': 'true',
            }.items(),
            condition=IfCondition(LaunchConfiguration('slam')),
        ),
        # navigation_launch
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav_launch),
            launch_arguments={
                'params_file': LaunchConfiguration('nav_params'),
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
            parameters=[{'use_sim_time': True,
                         'depth_veto': LaunchConfiguration('depth_veto')}],
        ),
        Node(
            # Converts stero depth camera into a 2d laser scan so slam_toolbox can use both LiDAR and depth camera together
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
            name='depth_to_scan',
            remappings=[('cloud_in', '/oak/stereo/depth/points'), ('scan', '/depth_scan')],
            parameters=[{
                'use_sim_time': True,
                'target_frame': 'laser',
                'min_height': 0.18,
                'max_height': 1.0,
                'angle_min': -3.14159,
                'angle_max': 3.14159,
                'angle_increment': 0.002095,
                'range_min': 1.0,
                'range_max': 12.0,
                'use_inf': True,
            }],
        ),
        Node(
            package='roomba_coverage', executable='coverage_tracker', name='coverage_tracker',
            parameters=[{'use_sim_time': True, 'cell_size': 0.25, 'mow_radius': 0.2}],
        ),
        Node(
            package='roomba_coverage', executable='coverage_planner', name='coverage_planner',
            parameters=[{'use_sim_time': True, 'goal_cost': 60, 'max_run': 3.0}],
            condition=IfCondition(LaunchConfiguration('coverage')),
        ),
    ])
