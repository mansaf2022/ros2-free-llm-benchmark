"""Pure safety-filter logic for the obstacle_stop node.

This module deliberately imports nothing from rclpy (standard library only)
so the filtering rules can be unit-tested without a running ROS graph.
All angles are in radians; the front of the robot is angle 0.
"""

import math
from typing import NamedTuple, Optional, Sequence


class FilterResult(NamedTuple):
    """Result of filtering one velocity command."""

    linear_x: float
    angular_z: float
    obstacle_detected: bool
    closest_range: Optional[float]


def validate_parameters(stop_distance, slow_distance, front_angle_deg,
                        scan_timeout):
    """Validate the node parameters, raising ValueError if invalid.

    Rules: every value must be finite and positive,
    ``stop_distance < slow_distance``, and the front half-angle must lie in
    (0, 180] degrees.
    """
    values = (
        ('stop_distance', stop_distance),
        ('slow_distance', slow_distance),
        ('front_angle_deg', front_angle_deg),
        ('scan_timeout', scan_timeout),
    )
    for name, value in values:
        try:
            numeric = float(value)
        except (TypeError, ValueError):
            raise ValueError(f'{name} must be a number, got {value!r}')
        if not math.isfinite(numeric):
            raise ValueError(f'{name} must be finite, got {value!r}')
        if numeric <= 0.0:
            raise ValueError(f'{name} must be positive, got {value!r}')
    if not float(stop_distance) < float(slow_distance):
        raise ValueError(
            'stop_distance '
            f'({stop_distance!r}) must be < slow_distance ({slow_distance!r})')
    if float(front_angle_deg) > 180.0:
        raise ValueError(
            f'front_angle_deg must be <= 180, got {front_angle_deg!r}')


def normalize_angle(angle):
    """Wrap *angle* (radians) into [-pi, pi)."""
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def closest_front_range(ranges, angle_min, angle_max=None, range_min=0.0,
                        range_max=math.inf, front_angle_rad=None,
                        angle_increment=None):
    """Return the closest valid range inside the front cone, or None.

    Args:
        ranges: sequence of LaserScan ranges (may contain NaN/inf).
        angle_min: angle (rad) of ``ranges[0]``.
        angle_max: angle (rad) of ``ranges[-1]``; used to derive the beam
            spacing when *angle_increment* is not given.
        range_min, range_max: valid-range bounds from the scan header fields;
            beams outside ``[range_min, range_max]`` are ignored.
        front_angle_rad: half-angle of the front cone centred on 0 rad.
        angle_increment: explicit beam spacing (rad) if available.

    Beams whose angle (wrapped to [-pi, pi)) lies outside the cone are
    ignored, as are non-finite ranges. Scans that only partially cover the
    cone are handled naturally: only the covered part of the cone is
    considered, and ``None`` is returned if no valid beam falls inside it.
    """
    if front_angle_rad is None:
        raise TypeError('front_angle_rad is required')
    if ranges is None:
        return None
    ranges = list(ranges)
    if not ranges:
        return None

    if angle_increment is not None and math.isfinite(float(angle_increment)) \
            and float(angle_increment) != 0.0:
        increment = float(angle_increment)
    elif len(ranges) > 1 and angle_max is not None \
            and math.isfinite(float(angle_max)):
        increment = (float(angle_max) - float(angle_min)) / (len(ranges) - 1)
    else:
        increment = 0.0

    closest = None
    for index, value in enumerate(ranges):
        try:
            beam_range = float(value)
        except (TypeError, ValueError):
            continue
        if not math.isfinite(beam_range):
            continue
        if beam_range < float(range_min) or beam_range > float(range_max):
            continue
        angle = normalize_angle(float(angle_min) + index * increment)
        if abs(angle) > float(front_angle_rad) + 1e-12:
            continue
        if closest is None or beam_range < closest:
            closest = beam_range
    return closest


def filter_command(linear_x, angular_z, closest_range, stop_distance,
                   slow_distance, scan_fresh=True):
    """Filter one forward/angular command given the closest front range.

    Behaviour:

    * No fresh scan (``scan_fresh`` is False): fail safe -- linear.x is
      forced to exactly 0.0 (no translation either way), angular.z passes
      through, and the obstacle flag is True.
    * ``closest_range < stop_distance``: forward motion is clamped to
      ``linear.x <= 0`` (reversing still allowed), angular.z passes through,
      obstacle flag True.
    * ``stop_distance <= closest_range < slow_distance``: a positive
      linear.x is scaled linearly from 0 at *stop_distance* to 1.0 at
      *slow_distance*; reversing is unchanged; obstacle flag False.
    * Otherwise (including ``closest_range is None``, i.e. no valid beam in
      the front cone): the command passes through unchanged, flag False.
    """
    linear_x = float(linear_x)
    angular_z = float(angular_z)
    stop_distance = float(stop_distance)
    slow_distance = float(slow_distance)

    if not scan_fresh:
        return FilterResult(0.0, angular_z, True, closest_range)

    if closest_range is None:
        return FilterResult(linear_x, angular_z, False, None)

    closest_range = float(closest_range)

    if closest_range < stop_distance:
        return FilterResult(min(linear_x, 0.0), angular_z, True,
                            closest_range)

    if closest_range < slow_distance:
        if linear_x > 0.0 and slow_distance > stop_distance:
            scale = (closest_range - stop_distance) / \
                (slow_distance - stop_distance)
            scale = max(0.0, min(1.0, scale))
            return FilterResult(linear_x * scale, angular_z, False,
                                closest_range)
        return FilterResult(linear_x, angular_z, False, closest_range)

    return FilterResult(linear_x, angular_z, False, closest_range)


# Short alias sometimes convenient in tests/callers.
filter_velocity = filter_command
