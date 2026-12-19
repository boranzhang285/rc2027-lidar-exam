"""WASD terminal teleoperation, with a dead-man timeout."""
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node

from .ros_contract import CMD, velocity


def main():
    if not sys.stdin.isatty():
        raise SystemExit('请在交互终端运行 exam_teleop。')
    rclpy.init()
    node = Node('exam_teleop')
    publisher = node.create_publisher(type(velocity()), CMD, 10)
    keys = {'w': (.35, 0.), 's': (-.25, 0.), 'a': (0., .85), 'd': (0., -.85), ' ': (0., 0.)}
    fd = sys.stdin.fileno()
    original = termios.tcgetattr(fd)
    deadline = 0.
    command = velocity()
    print('W/S 前后，A/D 转向，空格停车，Q 退出。', flush=True)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            if select.select([sys.stdin], [], [], .05)[0]:
                key = sys.stdin.read(1).lower()
                if key in ('q', ''):
                    break
                if key in keys:
                    command = velocity(*keys[key])
                    deadline = time.monotonic() + .25
            if time.monotonic() >= deadline:
                command = velocity()
            publisher.publish(command)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, original)
        if rclpy.ok():
            publisher.publish(velocity())
            rclpy.shutdown()
        node.destroy_node()
