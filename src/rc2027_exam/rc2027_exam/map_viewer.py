"""Publish saved 2D occupancy maps (/map) and 3D PCD maps (/exam/map_cloud) for RViz inspection."""
import math
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField

from .pcd_io import load_occupancy_map, load_pcd_xyz
from .ros_contract import LATCHED

MAP_CLOUD = '/exam/map_cloud'


def build_occupancy_grid(values, resolution, origin, frame_id='map'):
    """Construct a nav_msgs/OccupancyGrid from loaded map arrays."""
    msg = OccupancyGrid()
    msg.header.frame_id = frame_id
    height, width = values.shape
    msg.info.resolution = float(resolution)
    msg.info.width = int(width)
    msg.info.height = int(height)
    msg.info.origin.position.x = float(origin[0])
    msg.info.origin.position.y = float(origin[1])
    msg.info.origin.position.z = 0.0
    yaw = float(origin[2])
    msg.info.origin.orientation.z = math.sin(yaw / 2.0)
    msg.info.origin.orientation.w = math.cos(yaw / 2.0)
    msg.data = values.ravel().tolist()
    return msg


def build_point_cloud2(points, frame_id='map'):
    """Construct an XYZ float32 PointCloud2 without extra helper dependencies."""
    finite = points[np.isfinite(points).all(axis=1)]
    arr = np.ascontiguousarray(finite, dtype='<f4')
    msg = PointCloud2()
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = int(len(arr))
    msg.fields = [
        PointField(name=axis, offset=offset, datatype=PointField.FLOAT32, count=1)
        for axis, offset in (('x', 0), ('y', 4), ('z', 8))
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.is_dense = True
    msg.data = arr.tobytes()
    return msg


class ExamMapViewer(Node):
    def __init__(self):
        super().__init__('exam_map_viewer')
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('pcd_file', '')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('republish_period', 2.0)

        frame_id = self.get_parameter('frame_id').value
        map_yaml = self.get_parameter('map_yaml').value
        pcd_file = self.get_parameter('pcd_file').value
        if not map_yaml and not pcd_file:
            raise ValueError('至少需要提供 map_yaml 或 pcd_file 参数之一')

        self.grid_msg = None
        self.cloud_msg = None
        self.map_pub = None
        self.cloud_pub = None

        if map_yaml:
            path = Path(map_yaml)
            values, resolution, origin = load_occupancy_map(path)
            self.grid_msg = build_occupancy_grid(values, resolution, origin, frame_id=frame_id)
            self.map_pub = self.create_publisher(OccupancyGrid, '/map', LATCHED)
            occ = int(np.count_nonzero(values == 100))
            free = int(np.count_nonzero(values == 0))
            self.get_logger().info(
                f'已加载 2D 地图 {path}: {values.shape[1]}x{values.shape[0]}, '
                f'res={resolution:.3f} m/px, origin=({origin[0]:.2f}, {origin[1]:.2f}, {origin[2]:.2f}), '
                f'occupied={occ}, free={free}'
            )

        if pcd_file:
            path = Path(pcd_file)
            points = load_pcd_xyz(path)
            finite = points[np.isfinite(points).all(axis=1)]
            self.cloud_msg = build_point_cloud2(finite, frame_id=frame_id)
            self.cloud_pub = self.create_publisher(PointCloud2, MAP_CLOUD, LATCHED)
            if len(finite):
                zmin, zmax = float(finite[:, 2].min()), float(finite[:, 2].max())
                self.get_logger().info(
                    f'已加载 3D 点云 {path}: points={len(finite)}, z=[{zmin:.3f}, {zmax:.3f}] m'
                )

        self.publish_all()
        period = max(0.5, float(self.get_parameter('republish_period').value))
        self.create_timer(period, self.publish_all)

    def publish_all(self):
        stamp = self.get_clock().now().to_msg()
        if self.grid_msg is not None and self.map_pub is not None:
            self.grid_msg.header.stamp = stamp
            self.map_pub.publish(self.grid_msg)
        if self.cloud_msg is not None and self.cloud_pub is not None:
            self.cloud_msg.header.stamp = stamp
            self.cloud_pub.publish(self.cloud_msg)


def main():
    rclpy.init()
    node = ExamMapViewer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
