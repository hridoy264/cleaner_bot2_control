"""Simple LiDAR/ToF reactive obstacle-avoidance controller."""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32
from std_srvs.srv import SetBool

from .common import clamp


class ReactiveNavigator(Node):
    """Drive forward and turn toward the side with greater clearance."""

    def __init__(self) -> None:
        super().__init__('reactive_navigator')

        self.declare_parameter('initially_enabled', False)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('sensor_timeout', 1.0)
        self.declare_parameter('forward_speed', 0.16)
        self.declare_parameter('reverse_speed', 0.07)
        self.declare_parameter('turn_speed', 0.65)
        self.declare_parameter('front_blocked_distance', 0.40)
        self.declare_parameter('front_clear_distance', 0.55)
        self.declare_parameter('danger_distance', 0.16)
        self.declare_parameter('side_clear_distance', 0.22)
        self.declare_parameter('backup_duration', 0.8)
        self.declare_parameter('centering_gain', 0.45)

        self.enabled = bool(self.get_parameter('initially_enabled').value)
        self.state = 'FORWARD'
        self.backup_until_ns = 0
        self.turn_direction = 1.0

        self.values = {
            'lidar_front': math.inf,
            'lidar_left': math.inf,
            'lidar_right': math.inf,
            'tof_front': math.inf,
            'tof_left': math.inf,
            'tof_right': math.inf,
        }
        self.stamps = {key: 0 for key in self.values}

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
                lambda msg, name=key: self.sensor_callback(name, msg),
                10,
            )

        self.publisher = self.create_publisher(Twist, '/cmd_vel/reactive', 10)
        self.create_service(
            SetBool,
            '/cleaner_bot2/reactive_navigator/enable',
            self.enable_callback,
        )
        rate = max(1.0, float(self.get_parameter('publish_rate').value))
        self.create_timer(1.0 / rate, self.control_loop)

    def now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def sensor_callback(self, name: str, message: Float32) -> None:
        self.values[name] = float(message.data)
        self.stamps[name] = self.now_ns()

    def enable_callback(self, request: SetBool.Request, response: SetBool.Response):
        self.enabled = bool(request.data)
        self.state = 'FORWARD'
        self.publisher.publish(Twist())
        response.success = True
        response.message = 'Reactive navigation enabled' if self.enabled else 'Reactive navigation disabled'
        self.get_logger().info(response.message)
        return response

    def fresh_value(self, name: str) -> float:
        timeout = float(self.get_parameter('sensor_timeout').value)
        if self.stamps[name] <= 0:
            return math.inf
        if self.now_ns() - self.stamps[name] > int(timeout * 1e9):
            return math.inf
        return self.values[name]

    def control_loop(self) -> None:
        command = Twist()
        if not self.enabled:
            return

        if self.stamps['lidar_front'] <= 0:
            self.publisher.publish(command)
            return

        front = min(
            self.fresh_value('lidar_front'),
            self.fresh_value('tof_front'),
        )
        left = min(
            self.fresh_value('lidar_left'),
            self.fresh_value('tof_left'),
        )
        right = min(
            self.fresh_value('lidar_right'),
            self.fresh_value('tof_right'),
        )

        blocked = float(self.get_parameter('front_blocked_distance').value)
        clear = float(self.get_parameter('front_clear_distance').value)
        danger = float(self.get_parameter('danger_distance').value)
        side_clear = float(self.get_parameter('side_clear_distance').value)

        if self.state == 'BACKUP':
            if self.now_ns() < self.backup_until_ns:
                command.linear.x = -float(
                    self.get_parameter('reverse_speed').value
                )
            else:
                self.state = 'TURN'

        if self.state == 'FORWARD':
            if front <= danger:
                self.state = 'BACKUP'
                self.backup_until_ns = self.now_ns() + int(
                    float(self.get_parameter('backup_duration').value) * 1e9
                )
                self.turn_direction = 1.0 if left >= right else -1.0
                command.linear.x = -float(
                    self.get_parameter('reverse_speed').value
                )
            elif front <= blocked:
                self.state = 'TURN'
                self.turn_direction = 1.0 if left >= right else -1.0
            else:
                command.linear.x = float(
                    self.get_parameter('forward_speed').value
                )
                if math.isfinite(left) and math.isfinite(right):
                    error = left - right
                    command.angular.z = clamp(
                        float(self.get_parameter('centering_gain').value) * error,
                        -0.35,
                        0.35,
                    )

        if self.state == 'TURN':
            selected_side = left if self.turn_direction > 0.0 else right
            if front >= clear and selected_side >= side_clear:
                self.state = 'FORWARD'
                command.linear.x = float(
                    self.get_parameter('forward_speed').value
                )
            else:
                command.angular.z = self.turn_direction * float(
                    self.get_parameter('turn_speed').value
                )

        self.publisher.publish(command)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ReactiveNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()
