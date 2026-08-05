"""Final safety filter before the differential-drive controller."""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, String

from .common import clamp


class SafetyController(Node):
    """Apply deadman, obstacle, camera, and emergency-stop constraints."""

    def __init__(self) -> None:
        super().__init__('safety_controller')

        self.declare_parameter('input_topic', '/cmd_vel/requested')
        self.declare_parameter(
            'output_topic', '/base_controller/cmd_vel_unstamped'
        )
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('command_timeout', 0.6)
        self.declare_parameter('sensor_timeout', 1.0)
        self.declare_parameter('require_lidar', True)
        self.declare_parameter('require_front_tof', False)
        self.declare_parameter('camera_enabled', False)
        self.declare_parameter('front_stop_distance', 0.22)
        self.declare_parameter('front_slow_distance', 0.50)
        self.declare_parameter('side_stop_distance', 0.14)
        self.declare_parameter('maximum_forward_speed', 0.35)
        self.declare_parameter('maximum_reverse_speed', 0.10)
        self.declare_parameter('maximum_angular_speed', 1.5)

        self.requested = Twist()
        self.command_stamp_ns = 0
        self.emergency_stopped = False
        self.camera_obstacle = False

        self.distances = {
            'lidar_front': math.inf,
            'lidar_left': math.inf,
            'lidar_right': math.inf,
            'tof_front': math.inf,
            'tof_left': math.inf,
            'tof_right': math.inf,
        }
        self.distance_stamps = {key: 0 for key in self.distances}
        self.camera_stamp_ns = 0
        self.last_status = ''

        self.create_subscription(
            Twist,
            str(self.get_parameter('input_topic').value),
            self.command_callback,
            10,
        )
        for key, topic in (
            ('lidar_front', '/cleaner_bot2/lidar/front'),
            ('lidar_left', '/cleaner_bot2/lidar/left'),
            ('lidar_right', '/cleaner_bot2/lidar/right'),
            ('tof_front', '/cleaner_bot2/tof/front'),
            ('tof_left', '/cleaner_bot2/tof/left'),
            ('tof_right', '/cleaner_bot2/tof/right'),
        ):
            self.create_subscription(
                Float32,
                topic,
                lambda msg, name=key: self.distance_callback(name, msg),
                qos_profile_sensor_data,
            )

        self.create_subscription(
            Bool,
            '/cleaner_bot2/camera/obstacle_detected',
            self.camera_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Bool,
            '/cleaner_bot2/emergency_stop',
            self.estop_callback,
            10,
        )

        self.command_pub = self.create_publisher(
            Twist, str(self.get_parameter('output_topic').value), 10
        )
        self.status_pub = self.create_publisher(
            String, '/cleaner_bot2/safety/status', 10
        )

        rate = max(1.0, float(self.get_parameter('publish_rate').value))
        self.create_timer(1.0 / rate, self.control_loop)

    def now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def command_callback(self, message: Twist) -> None:
        self.requested = message
        self.command_stamp_ns = self.now_ns()

    def distance_callback(self, name: str, message: Float32) -> None:
        self.distances[name] = float(message.data)
        self.distance_stamps[name] = self.now_ns()

    def camera_callback(self, message: Bool) -> None:
        self.camera_obstacle = bool(message.data)
        self.camera_stamp_ns = self.now_ns()

    def estop_callback(self, message: Bool) -> None:
        self.emergency_stopped = bool(message.data)

    def fresh(self, stamp_ns: int, timeout: float | None = None) -> bool:
        if stamp_ns <= 0:
            return False
        if timeout is None:
            timeout = float(self.get_parameter('sensor_timeout').value)
        return self.now_ns() - stamp_ns <= int(timeout * 1e9)

    def fresh_distance(self, name: str) -> float:
        if self.fresh(self.distance_stamps[name]):
            return self.distances[name]
        return math.inf

    @staticmethod
    def copy_twist(source: Twist) -> Twist:
        target = Twist()
        target.linear.x = source.linear.x
        target.linear.y = source.linear.y
        target.linear.z = source.linear.z
        target.angular.x = source.angular.x
        target.angular.y = source.angular.y
        target.angular.z = source.angular.z
        return target

    def publish_status(self, text: str) -> None:
        if text == self.last_status:
            return
        self.last_status = text
        message = String()
        message.data = text
        self.status_pub.publish(message)
        self.get_logger().info(text)

    def control_loop(self) -> None:
        output = Twist()
        status = 'STOPPED: waiting for command'

        command_timeout = float(self.get_parameter('command_timeout').value)
        if self.emergency_stopped:
            status = 'STOPPED: emergency stop enabled'
        elif not self.fresh(self.command_stamp_ns, command_timeout):
            status = 'STOPPED: velocity command timeout'
        elif bool(self.get_parameter('require_lidar').value) and not self.fresh(
            self.distance_stamps['lidar_front']
        ):
            status = 'STOPPED: LiDAR data missing or stale'
        elif bool(self.get_parameter('require_front_tof').value) and not self.fresh(
            self.distance_stamps['tof_front']
        ):
            status = 'STOPPED: front ToF data missing or stale'
        else:
            output = self.copy_twist(self.requested)
            status = 'MOVING: command accepted'

            max_forward = float(
                self.get_parameter('maximum_forward_speed').value
            )
            max_reverse = float(
                self.get_parameter('maximum_reverse_speed').value
            )
            max_angular = float(
                self.get_parameter('maximum_angular_speed').value
            )
            output.linear.x = clamp(output.linear.x, -max_reverse, max_forward)
            output.angular.z = clamp(output.angular.z, -max_angular, max_angular)

            front = min(
                self.fresh_distance('lidar_front'),
                self.fresh_distance('tof_front'),
            )
            left = min(
                self.fresh_distance('lidar_left'),
                self.fresh_distance('tof_left'),
            )
            right = min(
                self.fresh_distance('lidar_right'),
                self.fresh_distance('tof_right'),
            )

            camera_blocked = (
                bool(self.get_parameter('camera_enabled').value)
                and self.fresh(self.camera_stamp_ns)
                and self.camera_obstacle
            )
            stop_distance = float(
                self.get_parameter('front_stop_distance').value
            )
            slow_distance = float(
                self.get_parameter('front_slow_distance').value
            )
            side_distance = float(
                self.get_parameter('side_stop_distance').value
            )

            if output.linear.x > 0.0 and (front <= stop_distance or camera_blocked):
                output.linear.x = 0.0
                status = 'LIMITED: forward obstacle detected'
            elif output.linear.x > 0.0 and front < slow_distance:
                scale = clamp(
                    (front - stop_distance) / max(0.001, slow_distance - stop_distance),
                    0.0,
                    1.0,
                )
                output.linear.x *= scale
                status = 'LIMITED: slowing near front obstacle'

            if output.angular.z > 0.0 and left <= side_distance:
                output.angular.z = 0.0
                status = 'LIMITED: left side blocked'
            elif output.angular.z < 0.0 and right <= side_distance:
                output.angular.z = 0.0
                status = 'LIMITED: right side blocked'

        self.command_pub.publish(output)
        self.publish_status(status)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafetyController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.command_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()
