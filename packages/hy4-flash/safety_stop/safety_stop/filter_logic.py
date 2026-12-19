"""Pure filtering logic for the ``safety_stop`` node.

This module intentionally has **no ROS / rclpy dependency** so that the
decision logic can be unit-tested without a ROS environment.  The node simply
passes the attributes of a ``LaserScan`` message and a ``Twist`` command into
these functions.
"""

import math


def _wrap_angle(angle):
    """Wrap an angle into [-pi, pi] so a cone centred on 0 rad works."""
    return math.atan2(math.sin(angle), math.cos(angle))


def closest_front_distance(scan, front_angle_deg):
    """Return the closest valid range inside the front cone, or ``None``.

    ``scan`` can be a real ``sensor_msgs/LaserScan`` or any object exposing
    ``angle_min``, ``angle_max``, ``angle_increment``, ``ranges``,
    ``range_min`` and ``range_max``.

    Each beam is checked at its own angle, so scans that cover only part of
    the cone are handled correctly: beams outside the cone are simply
    ignored.  NaN, infinity and readings outside ``range_min``/``range_max``
    are discarded.
    """
    half_cone = math.radians(front_angle_deg)
    increment = scan.angle_increment
    closest = None

    for index, distance in enumerate(scan.ranges):
        angle = _wrap_angle(scan.angle_min + index * increment)
        if not (-half_cone <= angle <= half_cone):
            continue
        if math.isnan(distance) or math.isinf(distance):
            continue
        if distance < scan.range_min or distance > scan.range_max:
            continue
        if closest is None or distance < closest:
            closest = distance

    return closest


def filter_command(linear_x, angular_z, closest, stop_distance, slow_distance):
    """Apply the safety filter to a commanded velocity.

    Args:
        linear_x: commanded forward velocity (m/s). Negative = reversing.
        angular_z: commanded yaw rate (rad/s), always passed through.
        closest: closest front obstacle distance, or ``None`` if none/stale.
        stop_distance: distance below which forward motion is stopped.
        slow_distance: distance at which full speed is allowed again.

    Returns:
        (linear_x, angular_z, obstacle_detected). ``obstacle_detected`` is
        True only when an obstacle is inside ``stop_distance``.
    """
    if closest is None:
        return linear_x, angular_z, False

    if closest < stop_distance:
        # Clamp forward motion to zero; reversing (negative x) stays allowed.
        return min(linear_x, 0.0), angular_z, True

    if closest < slow_distance:
        # Linear ramp: 0 at stop_distance, full command at slow_distance.
        fraction = (closest - stop_distance) / (slow_distance - stop_distance)
        fraction = max(0.0, min(1.0, fraction))
        if linear_x > 0.0:
            return linear_x * fraction, angular_z, False
        return linear_x, angular_z, False

    return linear_x, angular_z, False


def is_scan_stale(last_scan_time, now, timeout):
    """Return True when no scan has arrived within ``timeout`` seconds."""
    if last_scan_time is None:
        return True
    return (now - last_scan_time) > timeout


def validate_parameters(stop_distance, slow_distance, front_angle_deg, scan_timeout):
    """Validate parameter values; raise ``ValueError`` if any are invalid."""
    if stop_distance <= 0:
        raise ValueError('stop_distance must be positive')
    if slow_distance <= 0:
        raise ValueError('slow_distance must be positive')
    if stop_distance >= slow_distance:
        raise ValueError('stop_distance must be less than slow_distance')
    if front_angle_deg <= 0:
        raise ValueError('front_angle_deg must be positive')
    if scan_timeout <= 0:
        raise ValueError('scan_timeout must be positive')
