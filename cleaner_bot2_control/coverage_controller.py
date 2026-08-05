"""Basic odometry-based boustrophedon coverage controller."""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import SetBool

from .common import clamp, normalize_angle, quaternion_to_yaw


class CoverageController(Node):
    """Follow parallel lanes using odometry; the safety node handles obstacles."""

    def __init__(self) -> None:
        super().__init__('coverage_controller')

        self.declare_parameter('initially_enabled', False)
        self.declare_parameter('lane_length', 2.0)
        self.declare_parameter('lane_spacing', 0.28)
        self.declare_parameter('number_of_lanes', 5)
        self.declare_parameter('linear_speed', 0.14)
        self.declare_parameter('angular_speed', 0.55)
        self.declare_parameter('distance_tolerance', 0.04)
        self.declare_parameter('yaw_tolerance', 0.06)
        self.declare_parameter('publish_rate', 10.0)

        self.enabled = bool(self.get_parameter('initially_enabled').value)
        self.have_odom = False
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.state = 'FORWARD'
        self.lane_index = 0
        self.turn_sign = 1.0
        self.segment_start_x = 0.0
        self.segment_start_y = 0.0
        self.segment_start_yaw = 0.0
        self.target_yaw = 0.0

        self.publisher = self.create_publisher(Twist, '/cmd_vel/coverage', 10)
        self.create_subscription(
            Odometry,
            '/base_controller/odom',
            self.odom_callback,
            20,
        )
        self.create_service(
            SetBool,
            '/cleaner_bot2/coverage_controller/enable',
            self.enable_callback,
        )

        rate = max(1.0, float(self.get_parameter('publish_rate').value))
        self.create_timer(1.0 / rate, self.control_loop)

    def odom_callback(self, message: Odometry) -> None:
        self.x = message.pose.pose.position.x
        self.y = message.pose.pose.position.y
        q = message.pose.pose.orientation
        self.yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        if not self.have_odom:
            self.have_odom = True
            self.reset_pattern()

    def reset_pattern(self) -> None:
        self.state = 'FORWARD'
        self.lane_index = 0
        self.turn_sign = 1.0
        self.mark_segment_start()

    def mark_segment_start(self) -> None:
        self.segment_start_x = self.x
        self.segment_start_y = self.y
        self.segment_start_yaw = self.yaw

    def enable_callback(self, request: SetBool.Request, response: SetBool.Response):
        self.enabled = bool(request.data)
        if self.enabled and self.have_odom:
            self.reset_pattern()
        self.publisher.publish(Twist())
        response.success = True
        response.message = 'Coverage enabled' if self.enabled else 'Coverage disabled'
        self.get_logger().info(response.message)
        return response

    def travelled_distance(self) -> float:
        return math.hypot(
            self.x - self.segment_start_x,
            self.y - self.segment_start_y,
        )

    def begin_turn(self, next_state: str) -> None:
        self.state = next_state
        self.target_yaw = normalize_angle(
            self.yaw + self.turn_sign * math.pi / 2.0
        )

    def turn_command(self) -> tuple[Twist, bool]:
        command = Twist()
        error = normalize_angle(self.target_yaw - self.yaw)
        tolerance = float(self.get_parameter('yaw_tolerance').value)
        if abs(error) <= tolerance:
            return command, True

        speed = float(self.get_parameter('angular_speed').value)
        command.angular.z = clamp(2.0 * error, -speed, speed)
        return command, False

    def control_loop(self) -> None:
        if not self.enabled or not self.have_odom:
            return

        command = Twist()
        distance_tolerance = float(
            self.get_parameter('distance_tolerance').value
        )

        if self.state == 'FORWARD':
            lane_length = float(self.get_parameter('lane_length').value)
            if self.travelled_distance() >= lane_length - distance_tolerance:
                self.begin_turn('TURN_OUT')
            else:
                command.linear.x = float(
                    self.get_parameter('linear_speed').value
                )

        elif self.state == 'TURN_OUT':
            command, complete = self.turn_command()
            if complete:
                self.state = 'SHIFT'
                self.mark_segment_start()

        elif self.state == 'SHIFT':
            spacing = float(self.get_parameter('lane_spacing').value)
            if self.travelled_distance() >= spacing - distance_tolerance:
                self.begin_turn('TURN_IN')
            else:
                command.linear.x = float(
                    self.get_parameter('linear_speed').value
                )

        elif self.state == 'TURN_IN':
            command, complete = self.turn_command()
            if complete:
                self.lane_index += 1
                if self.lane_index >= int(
                    self.get_parameter('number_of_lanes').value
                ):
                    self.state = 'DONE'
                    self.enabled = False
                    self.get_logger().info('Coverage pattern complete')
                else:
                    self.turn_sign *= -1.0
                    self.state = 'FORWARD'
                    self.mark_segment_start()

        self.publisher.publish(command)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CoverageController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()
