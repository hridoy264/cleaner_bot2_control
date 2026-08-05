"""Priority-based velocity command multiplexer."""

from __future__ import annotations

from dataclasses import dataclass

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


@dataclass
class CommandSource:
    message: Twist
    stamp_ns: int = 0


class CmdVelMux(Node):
    """Select teleop, test, or autonomous commands by priority and freshness."""

    def __init__(self) -> None:
        super().__init__('cmd_vel_mux')

        self.declare_parameter('teleop_topic', '/cmd_vel/teleop')
        self.declare_parameter('test_topic', '/cmd_vel/test')
        self.declare_parameter('reactive_topic', '/cmd_vel/reactive')
        self.declare_parameter('coverage_topic', '/cmd_vel/coverage')
        self.declare_parameter('output_topic', '/cmd_vel/requested')
        self.declare_parameter('teleop_timeout', 0.6)
        self.declare_parameter('test_timeout', 0.6)
        self.declare_parameter('reactive_timeout', 0.6)
        self.declare_parameter('coverage_timeout', 0.6)
        self.declare_parameter('publish_rate', 20.0)

        self.sources = {
            'teleop': CommandSource(Twist()),
            'test': CommandSource(Twist()),
            'reactive': CommandSource(Twist()),
            'coverage': CommandSource(Twist()),
        }

        self.create_subscription(
            Twist,
            str(self.get_parameter('teleop_topic').value),
            lambda msg: self.command_callback('teleop', msg),
            10,
        )
        self.create_subscription(
            Twist,
            str(self.get_parameter('test_topic').value),
            lambda msg: self.command_callback('test', msg),
            10,
        )
        self.create_subscription(
            Twist,
            str(self.get_parameter('reactive_topic').value),
            lambda msg: self.command_callback('reactive', msg),
            10,
        )
        self.create_subscription(
            Twist,
            str(self.get_parameter('coverage_topic').value),
            lambda msg: self.command_callback('coverage', msg),
            10,
        )

        self.publisher = self.create_publisher(
            Twist, str(self.get_parameter('output_topic').value), 10
        )
        rate = max(1.0, float(self.get_parameter('publish_rate').value))
        self.create_timer(1.0 / rate, self.publish_selected_command)
        self.active_source = 'none'

    def command_callback(self, source: str, message: Twist) -> None:
        self.sources[source].message = message
        self.sources[source].stamp_ns = self.get_clock().now().nanoseconds

    def is_fresh(self, source: str) -> bool:
        timeout = float(self.get_parameter(f'{source}_timeout').value)
        age_ns = self.get_clock().now().nanoseconds - self.sources[source].stamp_ns
        return self.sources[source].stamp_ns > 0 and age_ns <= int(timeout * 1e9)

    def publish_selected_command(self) -> None:
        selected = 'none'
        command = Twist()

        for source in ('teleop', 'test', 'reactive', 'coverage'):
            if self.is_fresh(source):
                selected = source
                command = self.sources[source].message
                break

        self.publisher.publish(command)
        if selected != self.active_source:
            self.active_source = selected
            self.get_logger().info(f'Active velocity source: {selected}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CmdVelMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
