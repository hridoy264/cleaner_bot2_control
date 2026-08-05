"""Service-triggered safe motion test sequence."""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_srvs.srv import Trigger


class VelocityTest(Node):
    """Run a short forward-turn-stop sequence on request."""

    def __init__(self) -> None:
        super().__init__('velocity_test')

        self.declare_parameter('forward_speed', 0.10)
        self.declare_parameter('turn_speed', 0.45)
        self.declare_parameter('forward_duration', 2.0)
        self.declare_parameter('turn_duration', 2.0)
        self.declare_parameter('publish_rate', 20.0)

        self.publisher = self.create_publisher(Twist, '/cmd_vel/test', 10)
        self.create_service(
            Trigger,
            '/cleaner_bot2/run_motion_test',
            self.trigger_callback,
        )

        self.running = False
        self.start_ns = 0
        rate = max(1.0, float(self.get_parameter('publish_rate').value))
        self.create_timer(1.0 / rate, self.timer_callback)

    def trigger_callback(self, request, response):
        del request
        if self.running:
            response.success = False
            response.message = 'Motion test is already running'
            return response

        self.running = True
        self.start_ns = self.get_clock().now().nanoseconds
        response.success = True
        response.message = 'Started forward-turn-stop motion test'
        self.get_logger().info(response.message)
        return response

    def timer_callback(self) -> None:
        if not self.running:
            return

        elapsed = (self.get_clock().now().nanoseconds - self.start_ns) / 1e9
        forward_duration = float(self.get_parameter('forward_duration').value)
        turn_duration = float(self.get_parameter('turn_duration').value)
        command = Twist()

        if elapsed < forward_duration:
            command.linear.x = float(self.get_parameter('forward_speed').value)
        elif elapsed < forward_duration + turn_duration:
            command.angular.z = float(self.get_parameter('turn_speed').value)
        else:
            self.running = False
            self.get_logger().info('Motion test complete')

        self.publisher.publish(command)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VelocityTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()
