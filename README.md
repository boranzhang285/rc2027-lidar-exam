# RC2027 单人仿真考核 · 方向 A（2D 雷达）

基于 Ubuntu 22.04、ROS 2 Humble 和 Gazebo Classic 11。工作空间含两路二维扫描、SLAM Toolbox 建图、保存的迷宫地图，以及使用 AMCL 和 Nav2 的定位导航入口。工程参数、实测结果及排错过程见 [REPORT.md](REPORT.md)，AI 参与内容见 [AI_USE.md](AI_USE.md)。

## 安装和构建

```bash
sudo apt update
sudo apt install ros-humble-ros-base ros-humble-rviz2 gazebo \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-diff-drive-controller ros-humble-joint-state-broadcaster \
  ros-humble-slam-toolbox ros-humble-navigation2 ros-humble-nav2-bringup \
  python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml python3-pil

# 在本仓库根目录执行
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/local_setup.bash
```

每个新 Ubuntu 终端先进入工作空间根目录，再粘贴这两行。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
```

## 先测底盘，再测雷达

终端 1 启动裸车，看到小车和迷宫后保留这个窗口。

```bash
ros2 launch rc2027_exam exam_sim.launch.py track:=lidar sensor_profile:=bare gui:=true
```

终端 2 加载环境后运行遥控。按 W 前进、A 左转、空格停车。确认小车响应后在终端 2 按 Q，再到终端 1 按 Ctrl+C。

```bash
ros2 run rc2027_exam exam_teleop
```

在终端 1 重新启动，改用 `sensor_profile:=student` 加载雷达。

```bash
ros2 launch rc2027_exam exam_sim.launch.py track:=lidar sensor_profile:=student gui:=true rviz:=true
```

终端 2 查看扫描频率。看到 `average rate` 持续更新，表示雷达在发数据。按 Ctrl+C 结束频率检查。建图前可以在 RViz2 的 `Global Options` 里临时把 `Fixed Frame` 设为 `exam_odom` 看墙面扫描。

```bash
ros2 topic hz /exam/scan
```

## 定位与导航演示

终端 1 启动带雷达的仿真。如果上一节开的 Gazebo 还在运行，保留它，直接去终端 2。

```bash
ros2 launch rc2027_exam exam_sim.launch.py track:=lidar sensor_profile:=student gui:=true rviz:=true
```

终端 2 加载提交的地图并启动定位和导航：

```bash
ros2 launch rc2027_exam student_lidar_nav.launch.py map:="$PWD/maps/maze.yaml"
```

默认初始位姿是任务指定起点。在 RViz2 把 `Fixed Frame` 设为 `map`。如果小车从其他位置启动，可以用 **2D Pose Estimate** 重新给定位初值。看到地图和小车定位后，用 **2D Goal Pose** 在地图空地上给目标，或者在终端 3 发送 `map` 系目标：

```bash
ros2 topic pub --once --qos-durability transient_local /exam/mission/goal \
  geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 4.65, y: 5.40}, orientation: {w: 1.0}}}'
```

示例使用 `maze_spec.yaml` 定义的终点 `(4.65, 5.40)`。现场收到其他目标时，以评委发出的 `map` 系目标为准，RViz 选点时要给车体留出净空。要复现报告中的红块布置，可在仿真启动命令末尾添加 `cube_seed:=2`。导航时先退出键盘遥控并关闭建图节点。通过 `ros2 topic echo /exam/mission/status` 查看状态，到达并停稳后可用 `ros2 topic echo /exam/nav/arrived --qos-durability transient_local` 读取 `true`。

## 重新建图及离线展示

只开带雷达的仿真，在其他终端分别启动 SLAM 和平台提供的键盘遥控。把 RViz2 的 `Fixed Frame` 改回 `map`，看到第一片地图再开车。

```bash
# 建图终端
ros2 launch rc2027_exam student_lidar_slam.launch.py

# 遥控终端
ros2 run rc2027_exam exam_teleop
```

用 WASD 操车，空格停车，Q 退出。覆盖迷宫闭环和三处死胡同后，在工作空间根目录保存地图：

```bash
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -t /map -f "$PWD/maps/maze" --fmt pgm \
  --ros-args -p save_map_timeout:=12.0 -p map_subscribe_transient_local:=true
```

单独展示保存的地图时，先停止其他 `/map` 发布者：

```bash
ros2 launch rc2027_exam view_map.launch.py map:="$PWD/maps/maze.yaml"
```

现场将工作空间按 `<姓名>_lidar` 命名，放入考核机的 `rc2027_exam/` 下。
