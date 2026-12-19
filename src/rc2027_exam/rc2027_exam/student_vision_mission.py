"""Starter callbacks for RGB-D, localization, and vision-guided docking."""
import json

import rclpy
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker

from .ros_contract import (CMD, CUBE_BASE, CUBE_MAP, CUBE_MARKER, DEBUG_IMAGE, IMU,
                           LATCHED, LOC_PATH, ODOM, OFFSET, PERCEPTION, POSE, SECOND,
                           STATUS, now, status)


class VisionMission(Node):
    def __init__(self):
        super().__init__('student_vision_mission')
        self.declare_parameter('start_pose', [0.0, 0.0, 0.0])
        self.latest = {}
        self.start = now(self)
        for message, topic in (
            (Image, '/exam/camera/image_raw'), (CameraInfo, '/exam/camera/camera_info'),
            (Image, '/exam/camera/depth/image_raw'), (Odometry, ODOM), (Imu, IMU),
            (Point, OFFSET),
        ):
            qos = LATCHED if message is Point else qos_profile_sensor_data
            self.create_subscription(message, topic, lambda msg, name=topic: self.receive(name, msg), qos)
        self.poses = {topic: self.create_publisher(PoseStamped, topic, 10)
                      for topic in (POSE, CUBE_BASE, CUBE_MAP, SECOND)}
        self.cmd = self.create_publisher(Twist, CMD, 10)
        self.arrived = self.create_publisher(Bool, '/exam/vision/arrived', LATCHED)
        self.arrived.publish(Bool(data=False))
        self.status = self.create_publisher(String, STATUS, 10)
        self.perception = self.create_publisher(String, PERCEPTION, 10)
        # Optional RViz visualization publishers (pre-configured in config/exam_vision.rviz):
        self.cube_marker = self.create_publisher(Marker, CUBE_MARKER, 10)
        self.debug_image = self.create_publisher(Image, DEBUG_IMAGE, qos_profile_sensor_data)
        self.create_timer(.05, self.tick)

    def receive(self, topic, message):
        self.latest[topic] = message

    def tick(self):
        # TODO: synchronize image/depth, fit a cube, fuse odom/IMU and close the loop.
        command = Twist()
        self.cmd.publish(command)
        self.status.publish(status('vision', 'waiting', None, command, now(self) - self.start))
        self.perception.publish(String(data=json.dumps({
            'detected': False, 'confidence': 0., 'valid_depth_points': 0, 'frame_count': 0,
        })))


def main():
    rclpy.init()
    node = VisionMission()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
