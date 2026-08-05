"""Convert a 2D LaserScan into simple obstacle sectors."""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, Float32MultiArray, MultiArrayDimension

from .common import sector_min


class LidarProcessor(Node):
    """Publish front, left, and right minimum LiDAR distances."""

    def __init__(self) -> None:
        super().__init__('lidar_processor')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('front_half_angle_deg', 25.0)
        self.declare_parameter('side_inner_angle_deg', 25.0)
        self.declare_parameter('side_outer_angle_deg', 100.0)

        scan_topic = str(self.get_parameter('scan_topic').value)

        self.front_pub = self.create_publisher(
            Float32, '/cleaner_bot2/lidar/front', 10
        )
        self.left_pub = self.create_publisher(
            Float32, '/cleaner_bot2/lidar/left', 10
        )
        self.right_pub = self.create_publisher(
            Float32, '/cleaner_bot2/lidar/right', 10
        )
        self.array_pub = self.create_publisher(
            Float32MultiArray, '/cleaner_bot2/lidar/sectors', 10
        )

        self.create_subscription(
            LaserScan,
            scan_topic,
            self.scan_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(f'Listening for LiDAR data on {scan_topic}')

    @staticmethod
    def _publish_distance(publisher, value: float) -> None:
        message = Float32()
        message.data = float(value)
        publisher.publish(message)

    def scan_callback(self, scan: LaserScan) -> None:
        front_half = math.radians(
            float(self.get_parameter('front_half_angle_deg').value)
        )
        side_inner = math.radians(
            float(self.get_parameter('side_inner_angle_deg').value)
        )
        side_outer = math.radians(
            float(self.get_parameter('side_outer_angle_deg').value)
        )

        front = sector_min(scan, -front_half, front_half)
        left = sector_min(scan, side_inner, side_outer)
        right = sector_min(scan, -side_outer, -side_inner)

        self._publish_distance(self.front_pub, front)
        self._publish_distance(self.left_pub, left)
        self._publish_distance(self.right_pub, right)

        combined = Float32MultiArray()
        combined.layout.dim = [
            MultiArrayDimension(label='front_left_right', size=3, stride=3)
        ]
        combined.data = [float(front), float(left), float(right)]
        self.array_pub.publish(combined)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LidarProcessor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
