"""Minimal keyboard teleoperation for cleaner_bot2."""

from __future__ import annotations

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


HELP = """
Cleaner Bot 2 keyboard control
------------------------------
  w : forward
  s : backward
  a : turn left
  d : turn right
  x/space : stop
  q : increase speed
  z : decrease speed
  Ctrl+C : exit
"""


class KeyboardTeleop(Node):
    """Publish manual Twist commands to the command multiplexer."""

    def __init__(self) -> None:
        super().__init__('keyboard_teleop')
        self.declare_parameter('linear_speed', 0.16)
        self.declare_parameter('angular_speed', 0.70)
        self.declare_parameter('speed_step', 0.02)
        self.declare_parameter('publish_rate', 20.0)

        self.linear_speed = float(self.get_parameter('linear_speed').value)
        self.angular_speed = float(self.get_parameter('angular_speed').value)
        self.command = Twist()
        self.publisher = self.create_publisher(Twist, '/cmd_vel/teleop', 10)
        rate = max(1.0, float(self.get_parameter('publish_rate').value))
        self.create_timer(1.0 / rate, self.publish_command)

    def set_key(self, key: str) -> bool:
        """Update the current command. Return False to stop the program."""
        command = Twist()
        if key == 'w':
            command.linear.x = self.linear_speed
        elif key == 's':
            command.linear.x = -self.linear_speed
        elif key == 'a':
            command.angular.z = self.angular_speed
        elif key == 'd':
            command.angular.z = -self.angular_speed
        elif key in ('x', ' '):
            pass
        elif key == 'q':
            step = float(self.get_parameter('speed_step').value)
            self.linear_speed = min(0.35, self.linear_speed + step)
            self.get_logger().info(f'Linear speed: {self.linear_speed:.2f} m/s')
            return True
        elif key == 'z':
            step = float(self.get_parameter('speed_step').value)
            self.linear_speed = max(0.02, self.linear_speed - step)
            self.get_logger().info(f'Linear speed: {self.linear_speed:.2f} m/s')
            return True
        elif key == '\x03':
            return False
        else:
            return True

        self.command = command
        return True

    def publish_command(self) -> None:
        self.publisher.publish(self.command)


def read_key(settings) -> str:
    tty.setraw(sys.stdin.fileno())
    ready, _, _ = select.select([sys.stdin], [], [], 0.1)
    key = sys.stdin.read(1) if ready else ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def main(args=None) -> None:
    if not sys.stdin.isatty():
        print('keyboard_teleop must be run in an interactive terminal.')
        return

    settings = termios.tcgetattr(sys.stdin)
    rclpy.init(args=args)
    node = KeyboardTeleop()
    print(HELP)

    try:
        running = True
        while rclpy.ok() and running:
            rclpy.spin_once(node, timeout_sec=0.0)
            key = read_key(settings)
            if key:
                running = node.set_key(key)
    except KeyboardInterrupt:
        pass
    finally:
        node.command = Twist()
        node.publisher.publish(node.command)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()
