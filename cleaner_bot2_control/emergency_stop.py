"""Emergency-stop state manager with a ROS service."""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


class EmergencyStop(Node):
    """Publish a latched emergency-stop state controlled by SetBool."""

    def __init__(self) -> None:
        super().__init__('emergency_stop')
        self.declare_parameter('initially_stopped', False)
        self.stopped = bool(self.get_parameter('initially_stopped').value)

        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.publisher = self.create_publisher(
            Bool, '/cleaner_bot2/emergency_stop', qos
        )
        self.service = self.create_service(
            SetBool,
            '/cleaner_bot2/set_emergency_stop',
            self.service_callback,
        )
        self.publish_state()

    def publish_state(self) -> None:
        message = Bool()
        message.data = self.stopped
        self.publisher.publish(message)

    def service_callback(self, request: SetBool.Request, response: SetBool.Response):
        self.stopped = bool(request.data)
        self.publish_state()
        response.success = True
        response.message = (
            'Emergency stop ENABLED' if self.stopped else 'Emergency stop RELEASED'
        )
        self.get_logger().warning(response.message)
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = EmergencyStop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
