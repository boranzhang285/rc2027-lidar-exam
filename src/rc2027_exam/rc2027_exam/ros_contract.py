"""Common message, frame, and QoS conventions for exam nodes."""
import json
import math

from geometry_msgs.msg import PoseStamped, Twist
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from .maze_geometry import quaternion_yaw

CMD = '/exam/drive_controller/cmd_vel_unstamped'
ODOM = '/exam/drive_controller/odom'
IMU = '/exam/imu'
POSE = '/exam/localization/pose'
STATUS = '/exam/mission/status'
GOAL = '/exam/mission/goal'
OFFSET = '/exam/vision/target_offset'
CUBE_BASE = '/exam/target_cube/pose_base'
CUBE_MAP = '/exam/target_cube/pose_map'
CUBE_MARKER = '/exam/target_cube/marker'
SECOND = '/exam/vision/second_goal'
PERCEPTION = '/exam/perception/status'
DEBUG_IMAGE = '/exam/perception/debug_image'
LOC_PATH = '/exam/localization/path'
MAP_CLOUD = '/exam/map_cloud'
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def now(node):
    return node.get_clock().now().nanoseconds * 1e-9


def pose2(pose):
    return pose.position.x, pose.position.y, quaternion_yaw(pose.orientation)


def stamped_pose(stamp, x, y, yaw, z=0., frame='map'):
    message = PoseStamped()
    message.header.stamp = stamp
    message.header.frame_id = frame
    message.pose.position.x = float(x)
    message.pose.position.y = float(y)
    message.pose.position.z = float(z)
    message.pose.orientation.z = math.sin(yaw / 2)
    message.pose.orientation.w = math.cos(yaw / 2)
    return message


def velocity(linear=0., angular=0.):
    command = Twist()
    command.linear.x = float(linear)
    command.angular.z = float(angular)
    return command


def status(track, state, pose, cmd, elapsed, error=''):
    return String(data=json.dumps({
        'track': track, 'state': state, 'pose': pose,
        'cmd_vel': [cmd.linear.x, cmd.angular.z], 'elapsed_s': max(0., elapsed),
        'error_msg': error,
    }, allow_nan=False))
