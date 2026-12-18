"""ROSbot XL on the fenced lawn (grass_sim) with SLAM, Nav2 and RViz.

    ros2 launch roomba_sensors lawn.launch.py
    ros2 launch roomba_sensors lawn.launch.py z:=0.5 gui:=False show_rviz:=False slam:=False nav:=False
    ros2 launch roomba_sensors lawn.launch.py grass:=False      # no grass
    ros2 launch roomba_sensors lawn.launch.py blade:=1          # high cut
    ros2 launch roomba_sensors lawn.launch.py drive:=roam       # motion_control wanders and mows
    ros2 launch roomba_sensors lawn.launch.py drive:=pattern pattern_text:=UMN
    ros2 launch roomba_sensors lawn.launch.py drive:=pattern pattern_image:=/ws/my_picture.png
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
    grass_launch = os.path.join(
        get_package_share_directory('grass_sim'), 'launch', 'grass_cutting.launch.py')

    # added stuff for running on my mac
    on_mac = platform.system() == 'Darwin'
    gui = LaunchConfiguration('gui')
    server_headless = 'True' if on_mac else PythonExpression(
        ["'False' if '", gui, "'.lower() == 'true' else 'True'"])

    return LaunchDescription([
        DeclareLaunchArgument('show_rviz', default_value='True'),
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),  # keep Gazebo off the Wi-Fi
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        DeclareLaunchArgument('slam', default_value='True'),
        DeclareLaunchArgument('nav', default_value='True'),
        DeclareLaunchArgument('grass', default_value='True'),
        DeclareLaunchArgument('drive', default_value='none',
                              description='none (keyboard or Nav2 goals), roam, or pattern'),
        DeclareLaunchArgument('pattern_text', default_value='UMN'),
        DeclareLaunchArgument('pattern_image', default_value='',
                              description='black and white picture; black gets mowed'),
        DeclareLaunchArgument('pattern_size', default_value='6.0'),
        DeclareLaunchArgument('blade', default_value='3',
                              description='Blade level: 0 off, 1 high, 2 medium, 3 low'),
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
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(grass_launch),
            launch_arguments={
                'level': LaunchConfiguration('blade'),
                'blade_switch': PythonExpression(["'False' if '", LaunchConfiguration('drive'), "' == 'pattern' else 'True'"]),
                'cut_radius': PythonExpression(["'0.17' if '", LaunchConfiguration('drive'), "' == 'pattern' else '0.25'"]),
                'x': LaunchConfiguration('x'),
                'y': LaunchConfiguration('y'),
                'map_frame': PythonExpression(
                    ["'map' if '", LaunchConfiguration('slam'), "'.lower() == 'true' else 'odom'"]),
            }.items(),
            condition=IfCondition(LaunchConfiguration('grass')),
        ),
        Node(
            package='roomba_sensors', executable='depth_watch', name='depth_watch',
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('drive'), "' != 'none'"])),
        ),
        Node(
            package='roomba_motion', executable='motion_control', name='motion_control',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'mode': LaunchConfiguration('drive'),
                'pattern_text': LaunchConfiguration('pattern_text'),
                'pattern_image': LaunchConfiguration('pattern_image'),
                'pattern_size': LaunchConfiguration('pattern_size'),
                'spawn_x': LaunchConfiguration('x'),
                'spawn_y': LaunchConfiguration('y'),
            }],
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('drive'), "' != 'none'"])),
        ),
        Node(
            package='roomba_sensors', executable='scan_filter', name='scan_filter',
            parameters=[{'use_sim_time': True}],
        ),
    ])
