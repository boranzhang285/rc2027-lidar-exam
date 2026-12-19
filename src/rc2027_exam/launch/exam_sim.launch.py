"""Start the exam world and vehicle without a contestant solution."""
import math
import os
import shutil
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import yaml

from rc2027_exam.maze_geometry import default_cube_pose, sample_cube_pose
from rc2027_exam.urdf_composer import compose_urdf, profile_module


def configure(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('rc2027_exam'))
    spec = yaml.safe_load((share / 'config/maze_spec.yaml').read_text())
    track = arg('track')
    custom_module = arg('sensor_module').strip()
    model = Path(custom_module) if custom_module else profile_module(track, arg('sensor_profile'), arg('lidar_dim'), share)
    description = compose_urdf(share / 'urdf/exam_bot_base.urdf', model, track=track,
                               lidar_type=arg('lidar_type'),
                               controllers_path=share / 'config/exam_controllers.yaml')
    display = os.environ.get('DISPLAY')
    needs_render = track == 'vision' and model is not None or arg('lidar_type') == 'gpu'
    prefix = []
    if not display and needs_render:
        if not shutil.which('xvfb-run'):
            raise RuntimeError('相机/GPU 雷达需要 DISPLAY 或 xvfb-run（sudo apt install xvfb xauth）')
        prefix = ['xvfb-run', '-a']
    if not display and (arg('gui') == 'true' or arg('rviz') == 'true'):
        raise RuntimeError('GUI/RViz 需要 DISPLAY，请使用 gui:=false rviz:=false')
    world_file = share / ('worlds/vision_arena.world' if track == 'vision' else 'worlds/maze_exam.world')
    server = ExecuteProcess(
        cmd=[*prefix, 'gzserver', '--verbose', str(world_file),
             '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so'], output='screen')
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               namespace='exam', parameters=[{'robot_description': description, 'use_sim_time': True}])
    x, y, z, yaw = spec[f'{track}_start']
    spawn = Node(package='gazebo_ros', executable='spawn_entity.py', name='spawn_exam_bot',
                 arguments=['-entity', 'exam_bot', '-topic', '/exam/robot_description',
                            '-x', str(x), '-y', str(y), '-z', str(z), '-Y', str(yaw)])
    controllers = Node(package='controller_manager', executable='spawner', name='exam_controllers',
                       arguments=['joint_state_broadcaster', 'drive_controller', '-c',
                                  '/exam/controller_manager', '--controller-manager-timeout', '60'])

    def require_success(next_actions, description):
        def on_exit(event, _):
            if event.returncode:
                return [EmitEvent(event=Shutdown(reason=f'{description}: exit {event.returncode}'))]
            return next_actions
        return on_exit

    actions = [RegisterEventHandler(OnProcessExit(
        target_action=server, on_exit=[EmitEvent(event=Shutdown(reason='Gazebo server stopped'))])),
        server, rsp,
        RegisterEventHandler(OnProcessExit(target_action=spawn,
                                           on_exit=require_success([controllers], 'Robot spawn failed'))),
        RegisterEventHandler(OnProcessExit(target_action=controllers,
                                           on_exit=require_success([], 'Controller startup failed')))]
    preset = arg('cube_preset')
    if preset != 'absent':
        if preset == 'random':
            seed_text = arg('cube_seed').strip()
            seed_val = int(seed_text) if seed_text else None
            cube_pose = sample_cube_pose(spec, track, seed=seed_val)
        elif preset == 'default':
            cube_pose = default_cube_pose(spec, track)
        else:
            case = spec['cube']['cases'].get(preset)
            if case is None:
                raise ValueError(f'场景中没有立方体配置 {preset!r}')
            cube_pose = case['pose']
        cx, cy, cz, heading = cube_pose
        cube = Node(package='gazebo_ros', executable='spawn_entity.py', name='spawn_red_cube',
                    arguments=['-entity', 'red_cube', '-file', str(share / 'models/red_cube/model.sdf'),
                               '-x', str(cx), '-y', str(cy), '-z', str(cz),
                               '-Y', str(math.radians(heading))])
        actions += [RegisterEventHandler(OnProcessExit(target_action=cube,
                                                       on_exit=require_success([spawn], 'Cube spawn failed'))), cube]
    else:
        actions.append(spawn)
    if arg('gui') == 'true':
        actions.append(ExecuteProcess(cmd=['gzclient'], output='screen'))
    if arg('rviz') == 'true':
        default_rviz = 'config/exam_vision.rviz' if track == 'vision' else 'config/exam.rviz'
        rviz_cfg = arg('rviz_config') or str(share / default_rviz)
        actions.append(Node(package='rviz2', executable='rviz2',
                            arguments=['-d', rviz_cfg],
                            parameters=[{'use_sim_time': True}]))
    if arg('teleop') == 'true':
        terminal = shutil.which('xterm')
        if not terminal or not display:
            raise RuntimeError('teleop:=true 需要 xterm 和 DISPLAY。也可在另一终端运行 exam_teleop。')
        actions.append(ExecuteProcess(cmd=[terminal, '-T', 'Exam teleop', '-e', 'ros2', 'run',
                                           'rc2027_exam', 'exam_teleop'], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('track', default_value='lidar', choices=['lidar', 'vision']),
        DeclareLaunchArgument('sensor_profile', default_value='bare', choices=['bare', 'student']),
        DeclareLaunchArgument('sensor_module', default_value=''),
        DeclareLaunchArgument('lidar_dim', default_value='2d', choices=['2d', '3d']),
        DeclareLaunchArgument('lidar_type', default_value='cpu', choices=['cpu', 'gpu']),
        DeclareLaunchArgument('cube_preset', default_value='random',
                              choices=['random', 'default', 'absent']),
        DeclareLaunchArgument('cube_seed', default_value=''),
        DeclareLaunchArgument('rviz_config', default_value=''),
        *[DeclareLaunchArgument(name, default_value='false', choices=['true', 'false'])
          for name in ('gui', 'rviz', 'teleop')],
        OpaqueFunction(function=configure),
    ])
