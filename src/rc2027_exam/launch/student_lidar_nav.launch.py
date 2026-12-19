"""Localize in the saved maze and bridge the exam goals to Nav2."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('rc2027_exam'))
    params = str(share / 'config' / 'lidar_nav.yaml')
    servers = [
        ('nav2_map_server', 'map_server'),
        ('nav2_amcl', 'amcl'),
        ('nav2_controller', 'controller_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
        ('nav2_velocity_smoother', 'velocity_smoother'),
    ]
    nav_nodes = []
    for package, name in servers:
        settings = {'use_sim_time': True}
        remappings = []
        if name == 'map_server':
            settings['yaml_filename'] = LaunchConfiguration('map')
        if name in ('controller_server', 'behavior_server', 'velocity_smoother'):
            remappings.append(('cmd_vel', 'cmd_vel_nav'))
        if name == 'velocity_smoother':
            remappings.append(('cmd_vel_smoothed', 'cmd_vel'))
        nav_nodes.append(Node(
            package=package,
            executable=name,
            name=name,
            parameters=[params, settings],
            remappings=remappings,
            output='screen',
        ))
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(Path.cwd() / 'maps' / 'maze.yaml')),
        *nav_nodes,
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='exam_nav_lifecycle',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'bond_timeout': 16.0,
                'node_names': [name for _, name in servers],
            }],
        ),
        Node(
            package='rc2027_exam',
            executable='student_lidar_mission',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])
