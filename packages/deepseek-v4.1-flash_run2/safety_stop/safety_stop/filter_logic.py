"""Pure safety-filter logic for the ``obstacle_stop`` node.

This module deliberately does **not** import ``rclpy`` or any ROS message
package: everything here works on plain Python numbers and sequences, so it can
be unit tested with plain ``pytest`` without a running ROS graph.

Two pieces of functionality live here:

``min_range_in_cone``
    Reduce a ``sensor_msgs/LaserScan``-shaped array of ranges to the closest
    valid return inside the front cone.

``filter_twist``
    Decide what to do with a ``geometry_msgs/Twist`` command given the closest
    front range (and whether the scan is fresh).

The node in :mod:`safety_stop.obstacle_stop` is a thin ROS wrapper around these.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import List, Optional, Sequence, Tuple

#: Default parameter values (metres / degrees / seconds).
DEFAULT_STOP_DISTANCE = 0.5
DEFAULT_SLOW_DISTANCE = 1.0
DEFAULT_FRONT_ANGLE_DEG = 30.0
DEFAULT_SCAN_TIMEOUT = 0.5

#: Names of the parameters this package exposes.
PARAM_NAMES: Tuple[str, ...] = (
    'stop_distance',
    'slow_distance',
    'front_angle_deg',
    'scan_timeout',
)


class ParameterValidationError(ValueError):
    """Raised when a parameter set is not internally consistent."""


# ---------------------------------------------------------------------------
# Parameters
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class FilterParams:
    """Snapshot of the node parameters used by the filter.

    All distances are in metres, angles in degrees, timeouts in seconds.
    """

    stop_distance: float = DEFAULT_STOP_DISTANCE
    slow_distance: float = DEFAULT_SLOW_DISTANCE
    front_angle_deg: float = DEFAULT_FRONT_ANGLE_DEG
    scan_timeout: float = DEFAULT_SCAN_TIMEOUT

    @property
    def front_angle_rad(self) -> float:
        """Half-angle of the front cone in radians."""
        return math.radians(self.front_angle_deg)

    def with_updates(self, **changes: float) -> 'FilterParams':
        """Return a copy with ``changes`` applied (does not validate)."""
        return replace(self, **{k: float(v) for k, v in changes.items()})


def _as_float(name: str, value) -> float:
    """Convert ``value`` to float, rejecting bools and non-numeric types."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ParameterValidationError(f"'{name}' must be a number, got {value!r}")
    try:
        return float(value)
    except (TypeError, ValueError) as exc:  # pragma: no cover - defensive
        raise ParameterValidationError(f"'{name}' must be a number, got {value!r}") from exc


def validate_params(params: FilterParams) -> List[str]:
    """Return a list of human readable problems with ``params``.

    An empty list means the parameter set is valid. Returning *all* problems
    (instead of raising on the first one) makes the ROS ``set_parameters``
    rejection message much more useful.
    """
    errors: List[str] = []

    for name in ('stop_distance', 'slow_distance', 'front_angle_deg', 'scan_timeout'):
        value = getattr(params, name)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            errors.append(f"'{name}' must be a number, got {value!r}")
        elif not math.isfinite(float(value)):
            errors.append(f"'{name}' must be finite, got {value!r}")
        elif float(value) <= 0.0:
            errors.append(f"'{name}' must be > 0, got {value!r}")

    if not errors and not (params.stop_distance < params.slow_distance):
        errors.append(
            'stop_distance ({:.3f}) must be smaller than slow_distance ({:.3f})'.format(
                params.stop_distance, params.slow_distance
            )
        )

    if not errors and params.front_angle_deg > 180.0:
        errors.append(
            'front_angle_deg must be <= 180 (half-angle of the front cone), got {!r}'.format(
                params.front_angle_deg
            )
        )

    return errors


def params_or_raise(params: FilterParams) -> FilterParams:
    """Validate ``params`` and return them, raising on the first problem."""
    errors = validate_params(params)
    if errors:
        raise ParameterValidationError('; '.join(errors))
    return params


def build_params(values: dict) -> FilterParams:
    """Build a validated :class:`FilterParams` from a ``{name: value}`` mapping.

    Missing entries fall back to the defaults.
    """
    updates = {}
    for name in PARAM_NAMES:
        if name in values and values[name] is not None:
            updates[name] = _as_float(name, values[name])
    return params_or_raise(FilterParams(**updates))


# ---------------------------------------------------------------------------
# Laser scan reduction
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class FrontConeResult:
    """Result of scanning the front cone of a laser scan."""

    #: Closest valid range in the cone, or ``None`` if there is no valid return.
    min_range: Optional[float] = None
    #: Fraction (0..1) of the requested cone actually covered by the scan.
    covered_fraction: float = 0.0
    #: Number of rays of the scan that fall inside the cone.
    ray_count: int = 0


def normalize_angle(angle: float) -> float:
    """Wrap an angle into ``[-pi, pi]`` (the seam itself may land on either side)."""
    return math.atan2(math.sin(angle), math.cos(angle))


def min_range_in_cone(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    front_angle_deg: float,
) -> FrontConeResult:
    """Closest valid range inside the front cone centred on 0 rad.

    ``ranges`` is the raw ``LaserScan.ranges`` array. A ray is considered when

    * its angle (``angle_min + i * angle_increment``, wrapped to ``[-pi, pi)``)
      lies within ``+/- front_angle_deg`` of 0 rad, and
    * its value is finite (NaN and +/-inf are ignored) and within
      ``[range_min, range_max]``.

    Scans that do not cover the whole cone are handled naturally: only the rays
    that exist are examined, and ``covered_fraction`` reports how much of the
    cone the scan actually covers (so the node can warn about it).
    """
    empty = FrontConeResult()
    if front_angle_deg is None or front_angle_deg <= 0.0 or not ranges:
        return empty
    if not math.isfinite(angle_min) or not math.isfinite(angle_increment):
        return empty
    if angle_increment == 0.0:
        return empty
    if not math.isfinite(range_max) and range_max != math.inf:
        return empty
    if range_max <= range_min:
        return empty

    half_angle = min(math.radians(front_angle_deg), math.pi)

    best: Optional[float] = None
    ray_count = 0
    for index, raw in enumerate(ranges):
        angle = normalize_angle(angle_min + index * angle_increment)
        if abs(angle) > half_angle:
            continue
        ray_count += 1

        if raw is None:
            continue
        try:
            value = float(raw)
        except (TypeError, ValueError):  # pragma: no cover - defensive
            continue
        if not math.isfinite(value):
            continue
        if value < range_min or value > range_max:
            continue
        if best is None or value < best:
            best = value

    covered = 0.0
    if half_angle > 0.0:
        covered = ray_count * abs(angle_increment) / (2.0 * half_angle)
        covered = max(0.0, min(1.0, covered))

    return FrontConeResult(min_range=best, covered_fraction=covered, ray_count=ray_count)


# ---------------------------------------------------------------------------
# Command filtering
# ---------------------------------------------------------------------------
#: Reasons returned by :func:`filter_twist` (handy for logging / tests).
REASON_CLEAR = 'clear'
REASON_SLOW = 'slow'
REASON_STOP = 'stop'
REASON_STALE_SCAN = 'stale_scan'
REASON_NO_SCAN_DATA = 'no_scan_data'


@dataclass(frozen=True)
class FilterResult:
    """Filtered command plus some context for logging."""

    linear_x: float
    angular_z: float
    obstacle_detected: bool
    reason: str = REASON_CLEAR


def slow_scale(min_range: Optional[float], params: FilterParams) -> float:
    """Linear speed scale factor for a given front range.

    ``0.0`` at ``stop_distance``, ``1.0`` at ``slow_distance`` and above,
    linear in between. ``None`` (no data) means no scaling.
    """
    if min_range is None:
        return 1.0
    if min_range <= params.stop_distance:
        return 0.0
    if min_range >= params.slow_distance:
        return 1.0
    span = params.slow_distance - params.stop_distance
    if span <= 0.0:  # pragma: no cover - guarded by validate_params
        return 0.0
    return (min_range - params.stop_distance) / span


def filter_twist(
    linear_x: float,
    angular_z: float,
    params: FilterParams,
    min_front_range: Optional[float] = None,
    scan_fresh: bool = True,
) -> FilterResult:
    """Apply the safety policy to one velocity command.

    Parameters
    ----------
    linear_x, angular_z:
        The requested command (``/cmd_vel_in``).
    params:
        Validated :class:`FilterParams`.
    min_front_range:
        Closest valid range in the front cone, or ``None`` when the scan
        contains no usable return in the cone.
    scan_fresh:
        ``False`` when no ``/scan`` message arrived within ``scan_timeout``;
        the command is then treated as blind and forward motion is blocked.

    Policy
    ------
    * stale scan        -> forward ``linear.x`` forced to ``0`` (reversing is
      still allowed), ``angular.z`` untouched, ``obstacle_detected=True``.
    * ``r < stop_distance``     -> ``linear.x`` clamped to ``<= 0`` (never
      forward), ``angular.z`` passed through.
    * ``stop_distance <= r < slow_distance`` -> positive ``linear.x`` scaled
      linearly from ``0`` (at ``stop_distance``) to ``1`` (at ``slow_distance``);
      negative ``linear.x`` and ``angular.z`` pass through.
    * ``r >= slow_distance`` (or no data in the cone) -> unchanged.

    ``obstacle_detected`` is ``True`` whenever the front cone is closer than
    ``slow_distance`` (i.e. whenever the filter is doing something) or when the
    scan is stale / missing.
    """
    params_or_raise(params)

    lin = float(linear_x)
    ang = float(angular_z)
    if not math.isfinite(lin):
        lin = 0.0
    if not math.isfinite(ang):
        ang = 0.0

    if not scan_fresh:
        return FilterResult(
            linear_x=lin if lin <= 0.0 else 0.0,
            angular_z=ang,
            obstacle_detected=True,
            reason=REASON_STALE_SCAN,
        )

    if min_front_range is None:
        # Scan is fresh but nothing valid in the cone: nothing to react to.
        return FilterResult(
            linear_x=lin,
            angular_z=ang,
            obstacle_detected=False,
            reason=REASON_NO_SCAN_DATA,
        )

    distance = float(min_front_range)
    if not math.isfinite(distance):
        return FilterResult(
            linear_x=lin, angular_z=ang, obstacle_detected=False, reason=REASON_NO_SCAN_DATA
        )

    if distance < params.stop_distance:
        return FilterResult(
            linear_x=lin if lin <= 0.0 else 0.0,
            angular_z=ang,
            obstacle_detected=True,
            reason=REASON_STOP,
        )

    if distance < params.slow_distance:
        scale = slow_scale(distance, params)
        scaled = lin * scale if lin > 0.0 else lin
        return FilterResult(
            linear_x=scaled,
            angular_z=ang,
            obstacle_detected=True,
            reason=REASON_SLOW,
        )

    return FilterResult(
        linear_x=lin, angular_z=ang, obstacle_detected=False, reason=REASON_CLEAR
    )


def scan_is_fresh(
    now: float, last_scan_time: Optional[float], params: FilterParams
) -> bool:
    """``True`` if a scan arrived within ``params.scan_timeout`` seconds."""
    if last_scan_time is None:
        return False
    age = now - last_scan_time
    if age < 0.0:  # clock moved backwards; be permissive rather than stuck
        return True
    return age <= params.scan_timeout


__all__ = [
    'DEFAULT_FRONT_ANGLE_DEG',
    'DEFAULT_SCAN_TIMEOUT',
    'DEFAULT_SLOW_DISTANCE',
    'DEFAULT_STOP_DISTANCE',
    'FilterParams',
    'FilterResult',
    'FrontConeResult',
    'PARAM_NAMES',
    'ParameterValidationError',
    'REASON_CLEAR',
    'REASON_NO_SCAN_DATA',
    'REASON_SLOW',
    'REASON_STALE_SCAN',
    'REASON_STOP',
    'build_params',
    'filter_twist',
    'min_range_in_cone',
    'normalize_angle',
    'params_or_raise',
    'scan_is_fresh',
    'slow_scale',
    'validate_params',
]
