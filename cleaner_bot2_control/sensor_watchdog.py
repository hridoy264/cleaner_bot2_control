"""Publish ROS diagnostics for simulated robot sensor freshness."""

from __future__ import annotations

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan


class SensorWatchdog(Node):
    """Report whether required sensor and odometry topics are fresh."""

    def __init__(self) -> None:
        super().__init__('sensor_watchdog')
        self.declare_parameter('timeout', 2.0)
        self.declare_parameter('camera_required', False)

        self.stamps = {
            'lidar': 0,
            'front_tof': 0,
            'left_tof': 0,
            'right_tof': 0,
            'camera': 0,
            'odometry': 0,
        }

        for key, topic, message_type in (
            ('lidar', '/scan', LaserScan),
            ('front_tof', '/front_tof/range', LaserScan),
            ('left_tof', '/left_tof/range', LaserScan),
            ('right_tof', '/right_tof/range', LaserScan),
            ('camera', '/camera/image_raw', Image),
            ('odometry', '/base_controller/odom', Odometry),
        ):
            self.create_subscription(
                message_type,
                topic,
                lambda msg, name=key: self.message_callback(name, msg),
                qos_profile_sensor_data,
            )

        self.publisher = self.create_publisher(
            DiagnosticArray, '/diagnostics', 10
        )
        self.create_timer(1.0, self.publish_diagnostics)

    def message_callback(self, name: str, message) -> None:
        del message
        self.stamps[name] = self.get_clock().now().nanoseconds

    def publish_diagnostics(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        timeout = float(self.get_parameter('timeout').value)
        camera_required = bool(self.get_parameter('camera_required').value)
        output = DiagnosticArray()
        output.header.stamp = self.get_clock().now().to_msg()

        for name, stamp in self.stamps.items():
            required = name != 'camera' or camera_required
            age = float('inf') if stamp <= 0 else (now_ns - stamp) / 1e9
            fresh = age <= timeout

            status = DiagnosticStatus()
            status.name = f'cleaner_bot2/{name}'
            status.hardware_id = 'gazebo_simulation'
            if fresh:
                status.level = DiagnosticStatus.OK
                status.message = 'Topic is fresh'
            elif required:
                status.level = DiagnosticStatus.ERROR
                status.message = 'Required topic is missing or stale'
            else:
                status.level = DiagnosticStatus.WARN
                status.message = 'Optional topic is missing or stale'
            status.values = [KeyValue(key='age_seconds', value=f'{age:.3f}')]
            output.status.append(status)

        self.publisher.publish(output)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SensorWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
