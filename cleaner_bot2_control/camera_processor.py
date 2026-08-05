"""Optional monocular-camera obstacle heuristic.

This node is supplementary. LiDAR and ToF remain the primary safety sensors.
"""

from __future__ import annotations

import math

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32


class CameraProcessor(Node):
    """Detect large central image contours as a possible near obstacle."""

    def __init__(self) -> None:
        super().__init__('camera_processor')

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('roi_top_ratio', 0.35)
        self.declare_parameter('roi_bottom_ratio', 0.95)
        self.declare_parameter('roi_left_ratio', 0.25)
        self.declare_parameter('roi_right_ratio', 0.75)
        self.declare_parameter('minimum_contour_ratio', 0.18)
        self.declare_parameter('canny_low', 60)
        self.declare_parameter('canny_high', 160)

        topic = str(self.get_parameter('image_topic').value)
        self.obstacle_pub = self.create_publisher(
            Bool, '/cleaner_bot2/camera/obstacle_detected', 10
        )
        self.confidence_pub = self.create_publisher(
            Float32, '/cleaner_bot2/camera/obstacle_confidence', 10
        )
        self.create_subscription(
            Image,
            topic,
            self.image_callback,
            qos_profile_sensor_data,
        )
        self.get_logger().info(f'Listening for camera images on {topic}')

    @staticmethod
    def image_to_bgr(message: Image) -> np.ndarray | None:
        """Convert common ROS image encodings to a BGR NumPy array."""
        height = int(message.height)
        width = int(message.width)
        if height <= 0 or width <= 0:
            return None

        encoding = message.encoding.lower()
        data = np.frombuffer(message.data, dtype=np.uint8)

        try:
            if encoding in ('rgb8', 'bgr8'):
                image = data.reshape((height, int(message.step)))[:, : width * 3]
                image = image.reshape((height, width, 3))
                if encoding == 'rgb8':
                    image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
                return image

            if encoding in ('mono8', '8uc1'):
                image = data.reshape((height, int(message.step)))[:, :width]
                return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        except ValueError:
            return None

        return None

    def image_callback(self, message: Image) -> None:
        image = self.image_to_bgr(message)
        if image is None:
            self.get_logger().warning(
                f'Unsupported or malformed image encoding: {message.encoding}',
                throttle_duration_sec=5.0,
            )
            return

        height, width = image.shape[:2]
        top = int(height * float(self.get_parameter('roi_top_ratio').value))
        bottom = int(height * float(self.get_parameter('roi_bottom_ratio').value))
        left = int(width * float(self.get_parameter('roi_left_ratio').value))
        right = int(width * float(self.get_parameter('roi_right_ratio').value))

        roi = image[top:bottom, left:right]
        if roi.size == 0:
            return

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(
            gray,
            int(self.get_parameter('canny_low').value),
            int(self.get_parameter('canny_high').value),
        )
        edges = cv2.morphologyEx(
            edges,
            cv2.MORPH_CLOSE,
            np.ones((7, 7), dtype=np.uint8),
        )

        contours, _ = cv2.findContours(
            edges,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE,
        )
        roi_area = float(max(1, roi.shape[0] * roi.shape[1]))
        largest_area = max((cv2.contourArea(c) for c in contours), default=0.0)
        confidence = largest_area / roi_area
        threshold = float(self.get_parameter('minimum_contour_ratio').value)

        detected = Bool()
        detected.data = bool(math.isfinite(confidence) and confidence >= threshold)
        self.obstacle_pub.publish(detected)

        confidence_message = Float32()
        confidence_message.data = float(confidence)
        self.confidence_pub.publish(confidence_message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraProcessor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
