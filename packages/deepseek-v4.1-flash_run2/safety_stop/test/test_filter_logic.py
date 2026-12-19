"""Unit tests for the pure filtering logic (no ROS graph required)."""

import math

import pytest

from safety_stop.filter_logic import (
    FilterParams,
    ParameterValidationError,
    REASON_CLEAR,
    REASON_NO_SCAN_DATA,
    REASON_SLOW,
    REASON_STALE_SCAN,
    REASON_STOP,
    build_params,
    filter_twist,
    min_range_in_cone,
    normalize_angle,
    params_or_raise,
    scan_is_fresh,
    slow_scale,
    validate_params,
)

# A handy default parameter set: stop at 0.5 m, start slowing at 1.0 m,
# +/-30 deg front cone, 0.5 s scan timeout.
P = FilterParams()


def scan_of(ranges, angle_min=-math.pi, angle_increment=None, range_min=0.05, range_max=10.0):
    """Build the arguments for ``min_range_in_cone`` from a simple ray list."""
    if angle_increment is None:
        angle_increment = 2.0 * math.pi / len(ranges)
    return dict(
        ranges=list(ranges),
        angle_min=angle_min,
        angle_increment=angle_increment,
        range_min=range_min,
        range_max=range_max,
        front_angle_deg=30.0,
    )


def cone(ranges, angle_min=-math.pi, angle_increment=None, **kwargs):
    return min_range_in_cone(**scan_of(ranges, angle_min, angle_increment, **kwargs))


# ---------------------------------------------------------------------------
# min_range_in_cone
# ---------------------------------------------------------------------------
def test_cone_ignores_rays_outside_the_cone():
    # 4 rays over 360 deg: at -180, -90, 0 and +90 deg. Only the 0 deg ray is
    # inside the +/-30 deg cone.
    ranges = [0.10, 0.10, 3.00, 0.10]
    result = cone(ranges)
    assert result.min_range == pytest.approx(3.00)
    assert result.ray_count == 1


def test_cone_returns_closest_valid_range():
    # Rays every 10 deg from -40 to +40 deg, all 2.0 m except a 0.8 m one.
    angles = list(range(-40, 50, 10))
    ranges = [2.0] * len(angles)
    ranges[angles.index(10)] = 0.8
    increment = math.radians(10.0)
    result = min_range_in_cone(
        ranges=ranges,
        angle_min=math.radians(-40.0),
        angle_increment=increment,
        range_min=0.05,
        range_max=10.0,
        front_angle_deg=30.0,
    )
    assert result.min_range == pytest.approx(0.8)
    # -40 and +40 are outside +/-30 deg -> 7 rays inside.
    assert result.ray_count == 7
    # Coverage estimate saturates at 1.0 (7 rays * 10 deg is wider than the cone).
    assert result.covered_fraction == pytest.approx(1.0)


def test_cone_ignores_nan_and_inf():
    increment = math.radians(10.0)
    ranges = [float('nan'), float('inf'), float('-inf'), 1.5]
    result = min_range_in_cone(
        ranges=ranges,
        angle_min=math.radians(-15.0),
        angle_increment=increment,
        range_min=0.05,
        range_max=10.0,
        front_angle_deg=30.0,
    )
    assert result.min_range == pytest.approx(1.5)
    assert result.ray_count == 4


def test_cone_ignores_returns_outside_range_limits():
    increment = math.radians(10.0)
    # 0.01 m is below range_min, 50 m is above range_max.
    ranges = [0.01, 50.0, 2.0]
    result = min_range_in_cone(
        ranges=ranges,
        angle_min=math.radians(-10.0),
        angle_increment=increment,
        range_min=0.05,
        range_max=10.0,
        front_angle_deg=30.0,
    )
    assert result.min_range == pytest.approx(2.0)


def test_cone_returns_none_when_everything_invalid():
    # Rays do exist inside the cone (-0.2, 0.0, +0.2 rad) but all are unusable.
    result = min_range_in_cone(
        ranges=[float('nan'), float('inf'), 0.0],
        angle_min=-0.2,
        angle_increment=0.2,
        range_min=0.05,
        range_max=10.0,
        front_angle_deg=30.0,
    )
    assert result.min_range is None
    assert result.ray_count == 3
    assert result.covered_fraction > 0.0  # rays exist, they are just invalid


def test_cone_handles_scan_that_does_not_cover_the_cone():
    # A 180 deg scan from +90 to +270 deg looks backwards only: nothing valid
    # in the front cone, and coverage must be reported as zero.
    increment = math.radians(1.0)
    ranges = [1.0] * 181
    result = min_range_in_cone(
        ranges=ranges,
        angle_min=math.radians(90.0),
        angle_increment=increment,
        range_min=0.05,
        range_max=10.0,
        front_angle_deg=30.0,
    )
    assert result.min_range is None
    assert result.ray_count == 0
    assert result.covered_fraction == pytest.approx(0.0)


def test_cone_handles_partially_covering_scan():
    # Only the -30..0 deg half of the cone is covered (scan ends at 0 deg).
    increment = math.radians(1.0)
    ranges = [1.0] * 31  # angles -30, -29, ..., 0
    result = min_range_in_cone(
        ranges=ranges,
        angle_min=math.radians(-30.0),
        angle_increment=increment,
        range_min=0.05,
        range_max=10.0,
        front_angle_deg=30.0,
    )
    assert result.min_range == pytest.approx(1.0)
    assert 0.4 < result.covered_fraction < 0.6


def test_cone_handles_angle_wraparound():
    # Rays crossing the +/-pi seam must still be matched by wrapped angles.
    increment = math.radians(10.0)
    # angle_min = 170 deg -> angles 170, 180(=-180), 190(=-170) ... 230(=-130)
    result = min_range_in_cone(
        ranges=[0.3, 0.3, 0.3, 0.3, 0.3, 0.3, 0.3],
        angle_min=math.radians(170.0),
        angle_increment=increment,
        range_min=0.05,
        range_max=10.0,
        front_angle_deg=30.0,
    )
    assert result.min_range is None
    assert result.ray_count == 0


def test_cone_degenerate_inputs_are_safe():
    assert min_range_in_cone([], 0.0, 0.1, 0.05, 10.0, 30.0).min_range is None
    assert min_range_in_cone([1.0], 0.0, 0.0, 0.05, 10.0, 30.0).min_range is None
    assert min_range_in_cone([1.0], 0.0, 0.1, 0.05, 10.0, 0.0).min_range is None
    assert min_range_in_cone([1.0], 0.0, 0.1, 5.0, 1.0, 30.0).min_range is None


def test_normalize_angle():
    assert normalize_angle(0.0) == pytest.approx(0.0)
    assert normalize_angle(2.0 * math.pi) == pytest.approx(0.0, abs=1e-9)
    # +/-pi is the seam: it may come back as either sign, but must have magnitude pi.
    assert abs(normalize_angle(math.pi)) == pytest.approx(math.pi)
    assert normalize_angle(3.0 * math.pi / 2.0) == pytest.approx(-math.pi / 2.0)
    assert normalize_angle(-0.1) == pytest.approx(-0.1)


# ---------------------------------------------------------------------------
# filter_twist - stop zone
# ---------------------------------------------------------------------------
def test_clear_path_passes_command_through():
    result = filter_twist(0.5, 0.3, P, min_front_range=5.0)
    assert result.linear_x == pytest.approx(0.5)
    assert result.angular_z == pytest.approx(0.3)
    assert result.obstacle_detected is False
    assert result.reason == REASON_CLEAR


def test_obstacle_inside_stop_distance_blocks_forward_motion():
    result = filter_twist(0.5, 0.0, P, min_front_range=0.3)
    assert result.linear_x == pytest.approx(0.0)
    assert result.obstacle_detected is True
    assert result.reason == REASON_STOP


def test_obstacle_inside_stop_distance_allows_reversing():
    result = filter_twist(-0.4, 0.0, P, min_front_range=0.3)
    assert result.linear_x == pytest.approx(-0.4)
    assert result.obstacle_detected is True


def test_obstacle_inside_stop_distance_passes_rotation_through():
    result = filter_twist(0.5, -1.2, P, min_front_range=0.1)
    assert result.linear_x == pytest.approx(0.0)
    assert result.angular_z == pytest.approx(-1.2)


def test_exactly_at_stop_distance_is_not_stopped_but_scaled_to_zero():
    result = filter_twist(0.5, 0.0, P, min_front_range=0.5)
    assert result.linear_x == pytest.approx(0.0)
    assert result.reason == REASON_SLOW


# ---------------------------------------------------------------------------
# filter_twist - slow zone
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    'distance, expected_factor',
    [
        (0.5, 0.0),
        (0.625, 0.25),
        (0.75, 0.5),
        (0.875, 0.75),
    ],
)
def test_linear_scaling_in_slow_zone(distance, expected_factor):
    result = filter_twist(0.8, 0.0, P, min_front_range=distance)
    assert result.linear_x == pytest.approx(0.8 * expected_factor)
    assert result.angular_z == pytest.approx(0.0)
    assert result.obstacle_detected is True
    assert result.reason == REASON_SLOW


def test_at_slow_distance_full_speed_is_allowed():
    result = filter_twist(0.8, 0.0, P, min_front_range=1.0)
    assert result.linear_x == pytest.approx(0.8)
    assert result.reason == REASON_CLEAR


def test_slow_zone_does_not_touch_reverse_or_rotation():
    result = filter_twist(-0.3, 0.7, P, min_front_range=0.6)
    assert result.linear_x == pytest.approx(-0.3)
    assert result.angular_z == pytest.approx(0.7)


def test_slow_scale_helper():
    assert slow_scale(None, P) == pytest.approx(1.0)
    assert slow_scale(0.2, P) == pytest.approx(0.0)
    assert slow_scale(0.5, P) == pytest.approx(0.0)
    assert slow_scale(0.75, P) == pytest.approx(0.5)
    assert slow_scale(1.0, P) == pytest.approx(1.0)
    assert slow_scale(9.9, P) == pytest.approx(1.0)


def test_custom_parameters_are_honoured():
    params = FilterParams(stop_distance=0.2, slow_distance=0.4, front_angle_deg=10.0)
    assert filter_twist(1.0, 0.0, params, min_front_range=0.3).linear_x == pytest.approx(0.5)
    assert filter_twist(1.0, 0.0, params, min_front_range=0.1).linear_x == pytest.approx(0.0)


# ---------------------------------------------------------------------------
# filter_twist - stale / missing scan
# ---------------------------------------------------------------------------
def test_stale_scan_blocks_forward_motion():
    result = filter_twist(0.6, 0.0, P, min_front_range=9.0, scan_fresh=False)
    assert result.linear_x == pytest.approx(0.0)
    assert result.obstacle_detected is True
    assert result.reason == REASON_STALE_SCAN


def test_stale_scan_allows_reverse_and_rotation():
    result = filter_twist(-0.6, 1.0, P, min_front_range=None, scan_fresh=False)
    assert result.linear_x == pytest.approx(-0.6)
    assert result.angular_z == pytest.approx(1.0)


def test_fresh_scan_without_returns_in_cone_passes_through():
    result = filter_twist(0.6, 0.2, P, min_front_range=None, scan_fresh=True)
    assert result.linear_x == pytest.approx(0.6)
    assert result.angular_z == pytest.approx(0.2)
    assert result.obstacle_detected is False
    assert result.reason == REASON_NO_SCAN_DATA


def test_non_finite_command_is_neutralised():
    result = filter_twist(float('nan'), float('inf'), P, min_front_range=5.0)
    assert result.linear_x == pytest.approx(0.0)
    assert result.angular_z == pytest.approx(0.0)


# ---------------------------------------------------------------------------
# scan freshness
# ---------------------------------------------------------------------------
def test_scan_is_fresh():
    assert scan_is_fresh(now=10.0, last_scan_time=None, params=P) is False
    assert scan_is_fresh(now=10.0, last_scan_time=9.9, params=P) is True
    assert scan_is_fresh(now=10.0, last_scan_time=9.5, params=P) is True
    assert scan_is_fresh(now=10.0, last_scan_time=9.4, params=P) is False
    # Clock jumping backwards must not wedge the robot in "stale" forever.
    assert scan_is_fresh(now=1.0, last_scan_time=5.0, params=P) is True


# ---------------------------------------------------------------------------
# parameter validation
# ---------------------------------------------------------------------------
def test_default_parameters_are_valid():
    assert validate_params(FilterParams()) == []


@pytest.mark.parametrize(
    'kwargs',
    [
        {'stop_distance': 1.0, 'slow_distance': 1.0},   # not strictly smaller
        {'stop_distance': 1.5, 'slow_distance': 1.0},   # inverted
        {'stop_distance': 0.0},                         # not positive
        {'slow_distance': -1.0},
        {'front_angle_deg': 0.0},
        {'front_angle_deg': 181.0},
        {'scan_timeout': 0.0},
        {'stop_distance': float('nan')},
        {'slow_distance': float('inf')},
    ],
)
def test_invalid_parameters_are_rejected(kwargs):
    errors = validate_params(FilterParams(**kwargs))
    assert errors, f'{kwargs} should have been rejected'


def test_validation_reports_multiple_problems():
    errors = validate_params(FilterParams(stop_distance=-1.0, scan_timeout=-2.0))
    assert len(errors) >= 2


def test_params_or_raise():
    assert params_or_raise(FilterParams()) == FilterParams()
    with pytest.raises(ParameterValidationError):
        params_or_raise(FilterParams(stop_distance=2.0, slow_distance=1.0))


def test_filter_rejects_invalid_parameters():
    bad = FilterParams(stop_distance=2.0, slow_distance=1.0)
    with pytest.raises(ParameterValidationError):
        filter_twist(0.5, 0.0, bad, min_front_range=3.0)


def test_build_params():
    params = build_params({'stop_distance': 0.4, 'slow_distance': 0.9})
    assert params.stop_distance == pytest.approx(0.4)
    assert params.slow_distance == pytest.approx(0.9)
    assert params.front_angle_deg == pytest.approx(30.0)
    assert params.scan_timeout == pytest.approx(0.5)

    with pytest.raises(ParameterValidationError):
        build_params({'stop_distance': 2.0, 'slow_distance': 1.0})
    with pytest.raises(ParameterValidationError):
        build_params({'stop_distance': 'fast'})


def test_with_updates_does_not_mutate_original():
    updated = P.with_updates(stop_distance=0.3)
    assert updated.stop_distance == pytest.approx(0.3)
    assert P.stop_distance == pytest.approx(0.5)
    assert updated.front_angle_rad == pytest.approx(math.radians(30.0))


# ---------------------------------------------------------------------------
# End-to-end style check of the two pieces together
# ---------------------------------------------------------------------------
def test_scan_to_command_pipeline():
    # 61 rays, -30..+30 deg, 0.2 m in the middle -> hard stop.
    increment = math.radians(1.0)
    ranges = [3.0] * 61
    ranges[30] = 0.2
    result = min_range_in_cone(
        ranges=ranges,
        angle_min=math.radians(-30.0),
        angle_increment=increment,
        range_min=0.05,
        range_max=10.0,
        front_angle_deg=30.0,
    )
    assert result.min_range == pytest.approx(0.2)
    filtered = filter_twist(0.5, 0.1, P, min_front_range=result.min_range)
    assert filtered.linear_x == pytest.approx(0.0)
    assert filtered.angular_z == pytest.approx(0.1)
    assert filtered.obstacle_detected is True
