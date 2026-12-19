"""Adapt the exam ROS interface to Nav2 and guard the one chassis command."""
import math

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from .maze_geometry import quaternion_yaw
from .ros_contract import CMD, GOAL, LATCHED, LOC_PATH, ODOM, POSE, STATUS
from .ros_contract import now, pose2, stamp_seconds, status, velocity


BASE = 'exam_base_footprint'
MAP = 'map'
SCANS = ('/exam/scan', '/exam/scan_low')
MAX_DATA_AGE = 0.45
MAX_COMMAND_AGE = 0.30
DATA_RECOVERY_TIME = 2.0
ARRIVAL_RADIUS = 0.35


class LidarMission(Node):
    def __init__(self):
        super().__init__('student_lidar_mission')
        self.state = 'waiting'
        self.error = ''
        self.started = now(self)
        self.pending = None
        self.active_goal = None
        self.requesting = False
        self.goal_handle = None
        self.stopped_since = None
        self.stale_since = None
        self.path_published_at = 0.0
        self.last_velocity = None
        self.odom = None
        self.scan_data = {}
        self.path = Path()
        self.path.header.frame_id = MAP
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.cmd_pub = self.create_publisher(Twist, CMD, 10)
        self.pose_pub = self.create_publisher(PoseStamped, POSE, 10)
        self.path_pub = self.create_publisher(Path, LOC_PATH, 10)
        self.status_pub = self.create_publisher(String, STATUS, 10)
        self.arrived_pub = self.create_publisher(Bool, '/exam/nav/arrived', LATCHED)
        self.arrived_pub.publish(Bool(data=False))
        self.create_subscription(PoseStamped, GOAL, self.receive_goal, LATCHED)
        # RViz's interactive tool publishes a volatile PoseStamped.
        self.create_subscription(PoseStamped, '/exam/nav/goal', self.receive_goal, 10)
        self.create_subscription(Twist, '/cmd_vel', self.receive_velocity, 10)
        self.create_subscription(Odometry, ODOM, self.receive_odom, qos_profile_sensor_data)
        for topic in SCANS:
            self.create_subscription(
                LaserScan, topic,
                lambda message, key=topic: self.receive_scan(key, message),
                qos_profile_sensor_data,
            )
        self.create_timer(0.05, self.tick)

    def receive_goal(self, goal):
        x, y, _ = pose2(goal.pose)
        q = goal.pose.orientation
        norm = math.sqrt(q.x**2 + q.y**2 + q.z**2 + q.w**2)
        if goal.header.frame_id not in ('', MAP) or not all(map(math.isfinite, (x, y, norm))):
            self.get_logger().warn('Ignoring invalid goal. Use finite coordinates in map.')
            return
        if norm < 1e-6:
            q.w = 1.0
        else:
            q.x /= norm
            q.y /= norm
            q.z /= norm
            q.w /= norm
        goal.header.frame_id = MAP
        self.pending = goal
        self.started = now(self)
        self.last_velocity = None
        self.state = 'waiting'
        self.error = ''
        self.stopped_since = None
        self.stale_since = None
        self.arrived_pub.publish(Bool(data=False))
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()

    def receive_velocity(self, command):
        self.last_velocity = now(self), command

    def receive_odom(self, message):
        self.odom = message

    def receive_scan(self, key, message):
        try:
            transform = self.tf.lookup_transform(BASE, message.header.frame_id, Time()).transform
        except TransformException:
            return
        distances = np.asarray(message.ranges)
        angles = message.angle_min + message.angle_increment * np.arange(len(distances))
        valid = np.isfinite(distances) & (distances >= message.range_min) & (distances <= message.range_max)
        yaw = quaternion_yaw(transform.rotation)
        px = transform.translation.x + distances[valid] * np.cos(angles[valid] + yaw)
        py = transform.translation.y + distances[valid] * np.sin(angles[valid] + yaw)
        self.scan_data[key] = stamp_seconds(message.header.stamp), px, py

    def current_pose(self, tick_time):
        try:
            transform = self.tf.lookup_transform(MAP, BASE, Time())
        except TransformException:
            return None
        if tick_time - stamp_seconds(transform.header.stamp) > MAX_DATA_AGE:
            return None
        pose = PoseStamped()
        pose.header = transform.header
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = transform.transform.rotation
        return pose

    def publish_localization(self, pose):
        self.pose_pub.publish(pose)
        xy = pose2(pose.pose)[:2]
        last = self.path.poses[-1] if self.path.poses else None
        if last is None or math.dist(xy, pose2(last.pose)[:2]) >= 0.05:
            self.path.poses.append(pose)
            if len(self.path.poses) > 2400:
                del self.path.poses[0]
        tick_time = now(self)
        if tick_time - self.path_published_at >= 0.2:
            self.path.header.stamp = pose.header.stamp
            self.path_pub.publish(self.path)
            self.path_published_at = tick_time

    def try_dispatch(self):
        if self.requesting or self.goal_handle is not None or not self.navigator.server_is_ready():
            return
        self.active_goal = self.pending
        self.pending = None
        self.active_goal.header.stamp = self.get_clock().now().to_msg()
        request = NavigateToPose.Goal()
        request.pose = self.active_goal
        self.requesting = True
        self.navigator.send_goal_async(request).add_done_callback(self.on_accept)

    def on_accept(self, future):
        self.requesting = False
        try:
            handle = future.result()
        except Exception as exc:
            if self.pending is None:
                self.fail(f'Nav2 goal request failed: {exc}')
            return
        if not handle.accepted:
            if self.pending is None:
                self.fail('Nav2 rejected the goal')
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_result)
        if self.pending is not None or self.state == 'fault':
            handle.cancel_goal_async()
        else:
            self.last_velocity = None
            self.state = 'navigating'

    def on_result(self, future):
        self.goal_handle = None
        if self.pending is not None or self.state == 'fault':
            return
        try:
            result = future.result()
        except Exception as exc:
            self.fail(f'Nav2 action result failed: {exc}')
            return
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.state = 'settling'
            self.stopped_since = None
        else:
            self.fail(f'Nav2 action ended with status {result.status}')

    def fail(self, reason):
        self.state = 'fault'
        self.error = reason
        self.last_velocity = None
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.get_logger().warn(reason)

    def check_arrival(self, pose, tick_time):
        target_xy = pose2(self.active_goal.pose)[:2]
        if math.dist(target_xy, pose2(pose.pose)[:2]) > ARRIVAL_RADIUS:
            self.fail('Nav2 stopped outside the accepted goal radius')
            return
        motion = self.odom.twist.twist
        if abs(motion.linear.x) > 0.035 or abs(motion.angular.z) > 0.06:
            self.stopped_since = None
        elif self.stopped_since is None:
            self.stopped_since = tick_time
        elif tick_time - self.stopped_since >= 0.35:
            self.state = 'arrived'
            self.arrived_pub.publish(Bool(data=True))

    def guarded_velocity(self, tick_time):
        if self.last_velocity is None:
            return Twist()
        received, command = self.last_velocity
        linear, angular = command.linear.x, command.angular.z
        if tick_time - received > MAX_COMMAND_AGE or not all(map(math.isfinite, (linear, angular))):
            return Twist()
        linear = float(np.clip(linear, -0.6, 1.0))
        angular = float(np.clip(angular, -2.0, 2.0))
        for _, x, y in self.scan_data.values():
            if abs(linear) > 0.01:
                ahead = x if linear > 0 else -x
                limit = 0.36 + 0.22 * abs(linear)
                if np.any((ahead > 0.0) & (ahead < limit) & (np.abs(y) < 0.31)):
                    return Twist()
            if abs(angular) > 0.10 and np.any(np.hypot(x, y) < 0.35):
                return Twist()
        return velocity(linear, angular)

    def tick(self):
        tick_time = now(self)
        pose = self.current_pose(tick_time)
        if pose is not None:
            self.publish_localization(pose)
        fresh = (
            pose is not None
            and self.odom is not None
            and tick_time - stamp_seconds(self.odom.header.stamp) <= MAX_DATA_AGE
            and len(self.scan_data) == len(SCANS)
            and all(tick_time - stamp <= MAX_DATA_AGE for stamp, _, _ in self.scan_data.values())
        )
        command = Twist()
        if fresh and self.pending is not None:
            self.try_dispatch()
        if self.state in ('navigating', 'settling'):
            if not fresh:
                self.stopped_since = None
                if self.stale_since is None:
                    self.stale_since = tick_time
                elif tick_time - self.stale_since >= DATA_RECOVERY_TIME:
                    self.fail('Localization, odometry or scan data expired')
            else:
                self.stale_since = None
                if self.state == 'settling':
                    self.check_arrival(pose, tick_time)
                else:
                    command = self.guarded_velocity(tick_time)
        self.cmd_pub.publish(command)
        self.status_pub.publish(status(
            'lidar', self.state, pose2(pose.pose) if pose is not None else None,
            command, tick_time - self.started, self.error,
        ))


def main():
    rclpy.init()
    node = LidarMission()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
            rclpy.shutdown()
        node.destroy_node()
