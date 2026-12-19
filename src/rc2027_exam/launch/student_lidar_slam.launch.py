"""Start SLAM Toolbox with the exam robot's ground-level base frame."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory('rc2027_exam')) / 'config' / 'lidar_slam.yaml'
    return LaunchDescription([
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[str(config)],
            output='screen',
        ),
    ])
