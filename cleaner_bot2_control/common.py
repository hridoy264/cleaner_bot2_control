"""Shared helpers for cleaner_bot2 control nodes."""

from __future__ import annotations

import math
from typing import Iterable

from sensor_msgs.msg import LaserScan


def clamp(value: float, minimum: float, maximum: float) -> float:
    """Clamp value to the inclusive range [minimum, maximum]."""
    return max(minimum, min(maximum, value))


def finite_min(values: Iterable[float], default: float = math.inf) -> float:
    """Return the smallest finite positive value from an iterable."""
    valid = [value for value in values if math.isfinite(value) and value > 0.0]
    return min(valid) if valid else default


def scan_min(scan: LaserScan) -> float:
    """Return the minimum valid range from an entire LaserScan."""
    return finite_min(
        value
        for value in scan.ranges
        if scan.range_min <= value <= scan.range_max
    )


def sector_min(scan: LaserScan, start_angle: float, end_angle: float) -> float:
    """Return minimum valid range inside an angular sector in radians.

    Angles follow the LaserScan convention: zero forward, positive left,
    and negative right.
    """
    if not scan.ranges or scan.angle_increment == 0.0:
        return math.inf

    low = min(start_angle, end_angle)
    high = max(start_angle, end_angle)
    values = []

    for index, value in enumerate(scan.ranges):
        angle = scan.angle_min + index * scan.angle_increment
        if low <= angle <= high and scan.range_min <= value <= scan.range_max:
            if math.isfinite(value) and value > 0.0:
                values.append(value)

    return finite_min(values)


def normalize_angle(angle: float) -> float:
    """Normalize an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Convert quaternion components to planar yaw."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)
