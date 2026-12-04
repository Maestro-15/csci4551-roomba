"""ROSbot XL on the fenced 8x8 m lawn (grass_sim), with RViz showing its sensors.

    ros2 launch roomba_sensors lawn.launch.py
    ros2 launch roomba_sensors lawn.launch.py z:=0.5 show_rviz:=False

On macOS, Gazebo's window must run as a separate process:
    ros2 launch roomba_sensors lawn.launch.py headless:=True
    gz sim -g        (in a second terminal)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('roomba_sensors')
    lawn_world = os.path.join(
        get_package_share_directory('grass_sim'),
        'worlds', 'lawn_world', 'lawn_world.sdf')
    robot_sim = os.path.join(
        get_package_share_directory('rosbot_gazebo'), 'launch', 'simulation.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('show_rviz', default_value='True'),
        DeclareLaunchArgument('headless', default_value='False'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        # Terrain is 0-0.25 m tall; base_link rests ~0.1 m above the ground.
        DeclareLaunchArgument('z', default_value='0.4'),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(robot_sim),
            launch_arguments={
                'robot_model': 'rosbot_xl',
                'configuration': 'autonomy',      # LiDAR + depth camera
                'gz_world': lawn_world,
                'gz_headless_mode': LaunchConfiguration('headless'),
                'x': LaunchConfiguration('x'),
                'y': LaunchConfiguration('y'),
                'z': LaunchConfiguration('z'),
                'rviz': 'False',                  # turns off the default RViz; ours is below
            }.items(),
        ),
        Node(
            package='rviz2', executable='rviz2', name='lawn_rviz',
            arguments=['-d', os.path.join(share, 'config', 'lawn.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('show_rviz')),
        ),
    ])
