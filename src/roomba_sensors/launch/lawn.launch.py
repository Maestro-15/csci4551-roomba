"""ROSbot XL on the fenced lawn (grass_sim) with SLAM, Nav2 and RViz.

    ros2 launch roomba_sensors lawn.launch.py
    ros2 launch roomba_sensors lawn.launch.py z:=0.5 gui:=False show_rviz:=False slam:=False nav:=False
    ros2 launch roomba_sensors lawn.launch.py                   # drive:=coverage, the BFS stripe planner
    ros2 launch roomba_sensors lawn.launch.py drive:=roam       # motion_control wanders and mows
    ros2 launch roomba_sensors lawn.launch.py drive:=pattern pattern_text:=UMN
    ros2 launch roomba_sensors lawn.launch.py drive:=pattern pattern_image:=/ws/my_picture.png
    ros2 launch roomba_sensors lawn.launch.py drive:=none       # keyboard or RViz Nav2 goals
    ros2 launch roomba_sensors lawn.launch.py grass:=False      # no grass
    ros2 launch roomba_sensors lawn.launch.py blade:=1          # high cut
    ros2 launch roomba_sensors lawn.launch.py depth_veto:=False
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

    # macOS can't run the Gazebo GUI in the same process, so the server is always headless there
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

    drive = LaunchConfiguration('drive')

    def drive_is(*modes):
        return IfCondition(PythonExpression(["'", drive, "' in " + repr(modes)]))

    return LaunchDescription([
        DeclareLaunchArgument('show_rviz', default_value='True'),
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),  # keep Gazebo off the Wi-Fi
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        DeclareLaunchArgument('slam', default_value='True'),
        DeclareLaunchArgument('nav', default_value='True'),
        DeclareLaunchArgument('depth_veto', default_value='True'),
        DeclareLaunchArgument('slam_params', default_value=os.path.join(share, 'config', 'my_slam.yaml')),
        DeclareLaunchArgument('nav_params', default_value=os.path.join(share, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('grass', default_value='True'),
        DeclareLaunchArgument('drive', default_value='coverage',
                              description='coverage (BFS stripe planner through Nav2), roam, pattern, '
                                          'or none (keyboard or Nav2 goals)'),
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
                'gz_world': gz_world,
                'gz_headless_mode': server_headless,
                'x': LaunchConfiguration('x'),
                'y': LaunchConfiguration('y'),
                'z': LaunchConfiguration('z'),
                'rviz': 'False',                  # we start our own RViz below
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
            condition=drive_is('roam', 'pattern'),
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
            condition=drive_is('roam', 'pattern'),
        ),
        Node(
            package='roomba_sensors', executable='scan_filter', name='scan_filter',
            parameters=[{'use_sim_time': True,
                         'depth_veto': LaunchConfiguration('depth_veto')}],
        ),
        Node(
            # flattens the stereo depth cloud into /depth_scan for scan_filter and the costmaps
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
        # the tracker runs in every drive mode, so /coverage/percent compares coverage, roam and pattern
        Node(
            package='roomba_coverage', executable='coverage_tracker', name='coverage_tracker',
            parameters=[{'use_sim_time': True, 'cell_size': 0.25, 'mow_radius': 0.2}],
        ),
        Node(
            package='roomba_coverage', executable='coverage_planner', name='coverage_planner',
            parameters=[{'use_sim_time': True, 'goal_cost': 60, 'max_run': 3.0}],
            condition=drive_is('coverage'),
        ),
    ])
