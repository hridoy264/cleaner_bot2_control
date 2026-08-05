"""Process the three simulated ToF LaserScan topics."""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, Float32MultiArray, MultiArrayDimension

from .common import scan_min


class TofProcessor(Node):
    """Publish filtered front, left, and right ToF distances."""

    SENSOR_NAMES = ('front', 'left', 'right')

    def __init__(self) -> None:
        super().__init__('tof_processor')

        self.declare_parameter('front_topic', '/front_tof/range')
        self.declare_parameter('left_topic', '/left_tof/range')
        self.declare_parameter('right_topic', '/right_tof/range')
        self.declare_parameter('filter_alpha', 0.45)

        self.filtered = {name: math.inf for name in self.SENSOR_NAMES}
        self.publishers = {
            name: self.create_publisher(
                Float32, f'/cleaner_bot2/tof/{name}', 10
            )
            for name in self.SENSOR_NAMES
        }
        self.array_pub = self.create_publisher(
            Float32MultiArray, '/cleaner_bot2/tof/distances', 10
        )

        for name in self.SENSOR_NAMES:
            topic = str(self.get_parameter(f'{name}_topic').value)
            self.create_subscription(
                LaserScan,
                topic,
                lambda message, sensor=name: self.scan_callback(sensor, message),
                qos_profile_sensor_data,
            )
            self.get_logger().info(f'Listening for {name} ToF on {topic}')

    def scan_callback(self, sensor: str, scan: LaserScan) -> None:
        measurement = scan_min(scan)
        alpha = float(self.get_parameter('filter_alpha').value)

        previous = self.filtered[sensor]
        if math.isfinite(measurement):
            if math.isfinite(previous):
                measurement = alpha * measurement + (1.0 - alpha) * previous
            self.filtered[sensor] = measurement
        else:
            self.filtered[sensor] = math.inf

        output = Float32()
        output.data = float(self.filtered[sensor])
        self.publishers[sensor].publish(output)

        combined = Float32MultiArray()
        combined.layout.dim = [
            MultiArrayDimension(label='front_left_right', size=3, stride=3)
        ]
        combined.data = [
            float(self.filtered['front']),
            float(self.filtered['left']),
            float(self.filtered['right']),
        ]
        self.array_pub.publish(combined)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TofProcessor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
