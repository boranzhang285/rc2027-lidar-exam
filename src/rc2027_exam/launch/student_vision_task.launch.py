"""Contestant vision entry point. Start exam_sim separately."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start_pose', default_value='[0.0, 0.0, 0.0]'),
        Node(package='rc2027_exam', executable='student_vision_mission',
             parameters=[{'use_sim_time': True, 'start_pose': LaunchConfiguration('start_pose')}]),
    ])
