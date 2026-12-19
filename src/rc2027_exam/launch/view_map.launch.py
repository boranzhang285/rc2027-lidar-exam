"""Launch RViz2 with a saved 2D occupancy map and/or 3D PCD map for defense review."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def configure(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('rc2027_exam'))
    map_yaml = arg('map').strip()
    pcd_file = arg('pcd').strip()
    if not map_yaml and not pcd_file:
        raise RuntimeError('请传入 map:=/path/to/maze.yaml 和/或 pcd:=/path/to/maze.pcd')
    if map_yaml and not Path(map_yaml).is_file():
        raise RuntimeError(f'找不到 2D 地图 YAML：{map_yaml}')
    if pcd_file and not Path(pcd_file).is_file():
        raise RuntimeError(f'找不到 3D 点云 PCD：{pcd_file}')

    actions = [
        Node(
            package='rc2027_exam',
            executable='exam_map_viewer',
            name='exam_map_viewer',
            output='screen',
            parameters=[{
                'map_yaml': map_yaml,
                'pcd_file': pcd_file,
                'frame_id': arg('frame_id'),
                'use_sim_time': False,
            }],
        )
    ]
    if arg('rviz') == 'true':
        if not os.environ.get('DISPLAY'):
            raise RuntimeError('RViz2 需要有效的 DISPLAY；无显示环境请传入 rviz:=false')
        rviz_cfg = arg('rviz_config') or str(share / 'config/exam.rviz')
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='exam_map_rviz',
                arguments=['-d', rviz_cfg],
                parameters=[{'use_sim_time': False}],
                output='screen',
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='', description='ROS 2D 地图 YAML 路径'),
        DeclareLaunchArgument('pcd', default_value='', description='可选 3D 点云 PCD 路径'),
        DeclareLaunchArgument('frame_id', default_value='map'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value=''),
        OpaqueFunction(function=configure),
    ])
