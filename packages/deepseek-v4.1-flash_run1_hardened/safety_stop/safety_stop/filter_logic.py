"""
Pure filtering logic for the safety_stop obstacle filter.

This module deliberately has **no rclpy / ROS message imports** so that the
decision logic can be unit tested with plain pytest, without a running ROS
graph.  The node in :mod:`safety_stop.obstacle_stop` is a thin wrapper that
converts ROS messages into the plain values used here and converts the results
back into ``geometry_msgs/Twist`` / ``std_msgs/Bool``.

Geometry convention (ROS REP-103)
---------------------------------
``angle == 0`` is straight ahead, positive angles turn to the left.  The front
cone is therefore the set of beam angles ``theta`` with
``-half_angle <= theta <= half_angle`` where
``half_angle = radians(front_angle_deg)``.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence

# State labels returned by :func:`filter_command`.
STATE_CLEAR = 'clear'
STATE_SLOW = 'slow'
STATE_STOP = 'stop'
STATE_NO_SCAN = 'no_scan'
STATE_BLIND = 'blind'

# Cone assessment labels returned by :func:`assess_cone`.
CONE_OK = 'ok'                    # enough usable beams; closest may be None (all far)
CONE_BLOCKED = 'blocked'          # enough "too close to measure" beams -> obstacle at 0 m
CONE_BLIND = 'blind'              # too few usable beams (NaN / occluded sensor)
CONE_NO_COVERAGE = 'no_coverage'  # scan field of view does not overlap the cone


@dataclass(frozen=True)
class FilterConfig:
    """Tunable parameters of the safety filter (all distances in metres)."""

    stop_distance: float = 0.5
    slow_distance: float = 1.0
    front_angle_deg: float = 30.0
    scan_timeout: float = 0.5
    # Treat finite readings below range_min (and -inf) as "too close to measure".
    below_min_is_obstacle: bool = True
    # How many "too close" beams in the cone are needed before stopping
    # (filters single-beam noise). Capped at the number of beams in the cone.
    min_close_beams: int = 3
    # Fraction of beams in the cone that must be usable (not NaN); below this
    # the sensor is considered blind and forward motion is blocked.
    min_valid_ratio: float = 0.5


@dataclass(frozen=True)
class ConeAssessment:
    """What the scan says about the front cone."""

    status: str
    closest: Optional[float]
    total_beams: int = 0
    usable_beams: int = 0
    close_beams: int = 0


@dataclass(frozen=True)
class FilterResult:
    """Outcome of one filter evaluation."""

    linear_x: float
    angular_z: float
    obstacle_detected: bool
    closest_distance: Optional[float]
    state: str


def validate_config(
    stop_distance: float,
    slow_distance: float,
    front_angle_deg: float,
    scan_timeout: float,
    below_min_is_obstacle: bool = True,
    min_close_beams: int = 3,
    min_valid_ratio: float = 0.5,
) -> Optional[str]:
    """
    Validate a candidate parameter set.

    Returns ``None`` when the set is acceptable, otherwise a human readable
    reason string.  Used both by the node's ``on_set_parameters`` callback and
    by the unit tests.
    """
    if not isinstance(below_min_is_obstacle, bool):
        return 'below_min_is_obstacle must be a bool'
    if not isinstance(min_close_beams, int) or isinstance(min_close_beams, bool):
        return 'min_close_beams must be an integer'
    if min_close_beams < 1:
        return f'min_close_beams must be >= 1 (got {min_close_beams})'
    if (not isinstance(min_valid_ratio, (int, float)) or isinstance(min_valid_ratio, bool)
            or not math.isfinite(float(min_valid_ratio))
            or not 0.0 <= float(min_valid_ratio) <= 1.0):
        return f'min_valid_ratio must be within [0, 1] (got {min_valid_ratio})'
    for name, value in (
        ('stop_distance', stop_distance),
        ('slow_distance', slow_distance),
        ('front_angle_deg', front_angle_deg),
        ('scan_timeout', scan_timeout),
    ):
        if not isinstance(value, (int, float)) or isinstance(value, bool):
            return f'{name} must be a number'
        if not math.isfinite(float(value)):
            return f'{name} must be finite'
        if float(value) <= 0.0:
            return f'{name} must be > 0 (got {value})'

    if float(stop_distance) >= float(slow_distance):
        return (
            'stop_distance must be smaller than slow_distance '
            f'(got {stop_distance} >= {slow_distance})'
        )
    if float(front_angle_deg) > 180.0:
        return f'front_angle_deg must be <= 180 (got {front_angle_deg})'
    return None


def _finite(value) -> bool:
    return isinstance(value, (int, float)) and math.isfinite(float(value))


def cone_index_range(
    angle_min: float,
    angle_increment: float,
    num_ranges: int,
    half_angle: float,
) -> Optional[tuple[int, int]]:
    """
    Return the inclusive index range of beams inside ``[-half_angle, +half_angle]``.

    The requested cone is intersected with the scan's own field of view, so a
    scan that only partially covers the cone still yields the beams that do
    exist.  Returns ``None`` when the scan has no beam inside the cone at all
    (empty scan, degenerate angles, or a field of view that misses the cone
    completely).
    """
    if num_ranges <= 0:
        return None
    if not _finite(angle_min) or not _finite(angle_increment):
        return None
    if angle_increment == 0.0:
        return None
    if half_angle <= 0.0:
        return None

    scan_lo = float(angle_min)
    scan_hi = float(angle_min) + float(angle_increment) * (num_ranges - 1)
    fov_lo = min(scan_lo, scan_hi)
    fov_hi = max(scan_lo, scan_hi)

    lo = max(-half_angle, fov_lo)
    hi = min(half_angle, fov_hi)
    if hi < lo:
        return None

    # Convert the two angle bounds into indices.  Because the increment may be
    # negative we sort the two candidate indices before rounding.
    a = (lo - float(angle_min)) / float(angle_increment)
    b = (hi - float(angle_min)) / float(angle_increment)
    idx_lo = math.ceil(min(a, b) - 1e-9)
    idx_hi = math.floor(max(a, b) + 1e-9)

    idx_lo = max(idx_lo, 0)
    idx_hi = min(idx_hi, num_ranges - 1)
    if idx_hi < idx_lo:
        return None
    return idx_lo, idx_hi


def assess_cone(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    config: FilterConfig,
) -> ConeAssessment:
    """
    Classify every beam in the front cone following REP-117.

    * ``NaN``                      -> unusable (measurement error)
    * ``+inf`` or ``> range_max``  -> usable, free space (nothing in range)
    * ``-inf``                     -> usable, object too close to measure
    * finite ``< range_min``       -> too close if ``below_min_is_obstacle``,
                                      otherwise treated as unusable noise
    * otherwise                    -> usable, a real distance

    Decision order: no coverage -> blind -> blocked -> ok.
    """
    half_angle = math.radians(float(config.front_angle_deg))
    indices = cone_indices(angle_min, angle_increment, len(ranges), half_angle)
    if not indices:
        return ConeAssessment(status=CONE_NO_COVERAGE, closest=None)

    lo_bound = float(range_min) if _finite(range_min) else 0.0
    if _finite(range_max) and float(range_max) > 0.0:
        hi_bound = float(range_max)
    else:
        hi_bound = math.inf

    total = usable = close = 0
    closest: Optional[float] = None
    for index in indices:
        total += 1
        raw = ranges[index]
        try:
            value = float(raw)
        except (TypeError, ValueError):
            continue                      # garbage -> unusable
        if math.isnan(value):
            continue                      # measurement error -> unusable
        if value == -math.inf:
            usable += 1
            close += 1                    # REP-117: too close to measure
            continue
        if value == math.inf or value > hi_bound:
            usable += 1                   # free space
            continue
        if value < lo_bound:
            if config.below_min_is_obstacle:
                usable += 1
                close += 1
            continue                      # else: noise, unusable
        usable += 1
        if closest is None or value < closest:
            closest = value

    if usable / total < float(config.min_valid_ratio):
        return ConeAssessment(CONE_BLIND, None, total, usable, close)
    if close >= min(int(config.min_close_beams), total):
        return ConeAssessment(CONE_BLOCKED, 0.0, total, usable, close)
    return ConeAssessment(CONE_OK, closest, total, usable, close)


def wrap_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def cone_indices(
    angle_min: float,
    angle_increment: float,
    num_ranges: int,
    half_angle: float,
) -> list[int]:
    """
    Return indices of all beams whose wrapped angle lies in the front cone.

    Works per beam, so scans reported as ``0 .. 2*pi`` (front cone split across
    both ends of the array), negative increments and partial coverage are all
    handled.  Returns an empty list when no beam falls inside the cone.
    """
    if (num_ranges <= 0 or not _finite(angle_min) or not _finite(angle_increment)
            or angle_increment == 0.0 or half_angle <= 0.0):
        return []
    limit = half_angle + 1e-9
    return [
        i for i in range(num_ranges)
        if abs(wrap_angle(float(angle_min) + float(angle_increment) * i)) <= limit
    ]


def closest_range_in_cone(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    front_angle_deg: float,
    config: Optional[FilterConfig] = None,
) -> Optional[float]:
    """
    Return the closest front distance (convenience wrapper of :func:`assess_cone`).

    Returns ``0.0`` when the cone is blocked by too-close readings, ``None``
    when there is no coverage, the sensor is blind, or everything is free
    space, otherwise the closest real distance.
    """
    base = config or FilterConfig()
    cfg = FilterConfig(
        stop_distance=base.stop_distance,
        slow_distance=base.slow_distance,
        front_angle_deg=float(front_angle_deg),
        scan_timeout=base.scan_timeout,
        below_min_is_obstacle=base.below_min_is_obstacle,
        min_close_beams=base.min_close_beams,
        min_valid_ratio=base.min_valid_ratio,
    )
    return assess_cone(ranges, angle_min, angle_increment, range_min, range_max, cfg).closest


def scale_forward(linear_x: float, closest: float, config: FilterConfig) -> float:
    """
    Scale a *positive* linear.x between ``stop_distance`` and ``slow_distance``.

    Negative (reversing) commands are returned untouched.
    """
    if linear_x <= 0.0:
        return linear_x
    span = config.slow_distance - config.stop_distance
    if span <= 0.0:
        # Degenerate configuration: be conservative.
        return 0.0 if closest < config.slow_distance else linear_x
    factor = (closest - config.stop_distance) / span
    factor = min(1.0, max(0.0, factor))
    return linear_x * factor


def filter_command(
    linear_x: float,
    angular_z: float,
    closest_distance: Optional[float],
    config: FilterConfig,
    scan_fresh: bool = True,
    blind: bool = False,
) -> FilterResult:
    """
    Apply the safety policy to one velocity command.

    Policy
    ------
    * stale scan (``scan_fresh`` False): forward speed forced to ``<= 0``,
      rotation passed through, ``obstacle_detected`` False;
    * blind sensor / no cone coverage (``blind`` True): forward speed forced
      to ``<= 0``, rotation passed through, ``obstacle_detected`` True;
    * ``closest_distance is None`` (cone entirely free space): unchanged;
    * ``closest < stop_distance``: forward speed clamped to ``<= 0``,
      rotation passed through, ``obstacle_detected`` True;
    * ``stop_distance <= closest < slow_distance``: positive linear.x scaled
      linearly from 0 to full, rotation passed through,
      ``obstacle_detected`` False;
    * otherwise: command unchanged.
    """
    if not scan_fresh:
        return FilterResult(
            linear_x=min(float(linear_x), 0.0),
            angular_z=float(angular_z),
            obstacle_detected=False,
            closest_distance=None,
            state=STATE_NO_SCAN,
        )

    if blind:
        return FilterResult(
            linear_x=min(float(linear_x), 0.0),
            angular_z=float(angular_z),
            obstacle_detected=True,
            closest_distance=None,
            state=STATE_BLIND,
        )

    if closest_distance is None:
        # Enough usable beams, all reporting free space (+inf / > range_max).
        return FilterResult(
            linear_x=float(linear_x),
            angular_z=float(angular_z),
            obstacle_detected=False,
            closest_distance=None,
            state=STATE_CLEAR,
        )

    closest = float(closest_distance)

    if closest < config.stop_distance:
        return FilterResult(
            linear_x=min(float(linear_x), 0.0),
            angular_z=float(angular_z),
            obstacle_detected=True,
            closest_distance=closest,
            state=STATE_STOP,
        )

    if closest < config.slow_distance:
        return FilterResult(
            linear_x=scale_forward(float(linear_x), closest, config),
            angular_z=float(angular_z),
            obstacle_detected=False,
            closest_distance=closest,
            state=STATE_SLOW,
        )

    return FilterResult(
        linear_x=float(linear_x),
        angular_z=float(angular_z),
        obstacle_detected=False,
        closest_distance=closest,
        state=STATE_CLEAR,
    )
