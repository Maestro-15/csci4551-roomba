from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('level', default_value='3',
                              description='Blade level: 0 off, 1 high, 2 medium, 3 low'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('blade_switch', default_value='True',
                              description='False when something else (pattern mowing) runs the blade'),
        DeclareLaunchArgument('cut_radius', default_value='0.25'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='grass_gz_bridge',
             arguments=[
                 '/world/lawn_world/create@ros_gz_interfaces/srv/SpawnEntity',
                 '/world/lawn_world/remove@ros_gz_interfaces/srv/DeleteEntity',
             ]),
        Node(package='grass_sim', executable='grass_view_node', output='screen'),
        Node(package='grass_sim', executable='blade_switch',
             parameters=[{'level': LaunchConfiguration('level')}],
             condition=IfCondition(LaunchConfiguration('blade_switch'))),
        Node(package='grass_sim', executable='slam_pose_relay',
             parameters=[{'map_frame': LaunchConfiguration('map_frame'),
                          'use_sim_time': True}]),
        Node(package='grass_sim', executable='grass_robot_node', output='screen',
             parameters=[{
                 'pose_topic': '/grass/robot_pose',
                 'robot_radius': LaunchConfiguration('cut_radius'),
                 'spawn_x': LaunchConfiguration('x'),
                 'spawn_y': LaunchConfiguration('y'),
                 'spawn_yaw': LaunchConfiguration('yaw'),
             }]),
    ])
