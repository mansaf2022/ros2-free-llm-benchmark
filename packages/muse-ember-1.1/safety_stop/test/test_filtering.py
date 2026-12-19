"""Unit tests for the pure filtering logic (no rclpy required)."""

import math
import sys
from pathlib import Path

# Make the package importable when running pytest straight from the
# package source tree (before/without sourcing an install).
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import pytest

from safety_stop.filtering import (
    closest_front_range,
    filter_command,
    normalize_angle,
    validate_parameters,
)

DEG = math.pi / 180.0
STOP = 0.5
SLOW = 1.0
FRONT = 30.0 * DEG


def scan_with(angle_min_deg, angle_max_deg, ranges, range_min=0.05,
              range_max=10.0):
    return dict(
        ranges=ranges,
        angle_min=angle_min_deg * DEG,
        angle_max=angle_max_deg * DEG,
        range_min=range_min,
        range_max=range_max,
        front_angle_rad=FRONT,
    )


# --- closest_front_range ----------------------------------------------------

def test_closest_picks_minimum_inside_cone_only():
    # Beams at -40, 0, +40 deg; only the centre beam is in the +-30 deg cone.
    result = closest_front_range(**scan_with(-40, 40, [0.2, 2.0, 0.3]))
    assert result == pytest.approx(2.0)


def test_closest_ignores_beams_outside_cone():
    # Beams at -90, -45, 0, +45, +90 deg: front beam far, every side beam
    # close. Only the centre beam is inside the +-30 deg cone.
    result = closest_front_range(**scan_with(-90, 90, [0.1, 0.1, 3.0, 0.1, 0.1]))
    assert result == pytest.approx(3.0)


def test_closest_ignores_nan_inf_and_out_of_range():
    ranges = [float('nan'), float('inf'), 0.01, 99.0, 2.5]
    result = closest_front_range(**scan_with(-20, 20, ranges))
    assert result == pytest.approx(2.5)


def test_closest_none_when_no_valid_beam_in_cone():
    result = closest_front_range(
        **scan_with(-20, 20, [float('nan'), float('inf')]))
    assert result is None
    assert closest_front_range(**scan_with(-20, 20, [])) is None


def test_closest_wraps_360_degree_scan():
    # 0..360 deg scan: beam at 350 deg is really -10 deg (in cone),
    # beam at 180 deg is behind the robot (out of cone).
    result = closest_front_range(**scan_with(0, 360, [5.0, 0.2, 5.0, 5.0]))
    # Angles: 0, 120, 240(=-120), 360(=0). Only 0 and 360 are in cone -> 5.0.
    assert result == pytest.approx(5.0)


def test_closest_handles_partial_cone_coverage():
    # Scan covers only 40..80 deg: nothing in the front cone -> None.
    assert closest_front_range(**scan_with(40, 80, [0.2, 0.2])) is None
    # Scan covers -10..10 deg (part of the cone) with a close beam -> found.
    result = closest_front_range(**scan_with(-10, 10, [0.4, 3.0, 3.0]))
    assert result == pytest.approx(0.4)


def test_closest_single_beam_at_zero():
    result = closest_front_range(**scan_with(0, 0, [0.7]))
    assert result == pytest.approx(0.7)


def test_closest_uses_explicit_angle_increment():
    result = closest_front_range(
        ranges=[0.2, 5.0, 5.0], angle_min=0.0, angle_max=0.0,
        range_min=0.05, range_max=10.0, front_angle_rad=FRONT,
        angle_increment=80.0 * DEG)  # beams at 0, 80, 160 deg
    assert result == pytest.approx(0.2)


def test_normalize_angle():
    assert normalize_angle(3 * math.pi) == pytest.approx(-math.pi)
    assert normalize_angle(-350 * DEG) == pytest.approx(10 * DEG)


# --- filter_command ----------------------------------------------------------

def test_stop_zone_clamps_forward_but_allows_reverse_and_turn():
    fwd = filter_command(1.0, 0.7, 0.3, STOP, SLOW)
    assert fwd.linear_x == pytest.approx(0.0)
    assert fwd.angular_z == pytest.approx(0.7)
    assert fwd.obstacle_detected is True

    rev = filter_command(-0.5, -0.2, 0.3, STOP, SLOW)
    assert rev.linear_x == pytest.approx(-0.5)
    assert rev.angular_z == pytest.approx(-0.2)
    assert rev.obstacle_detected is True


def test_slow_zone_scales_forward_linearly():
    # Midway between stop and slow -> half speed.
    mid = filter_command(1.0, 0.3, 0.75, STOP, SLOW)
    assert mid.linear_x == pytest.approx(0.5)
    assert mid.angular_z == pytest.approx(0.3)
    assert mid.obstacle_detected is False
    # At slow_distance -> full speed.
    assert filter_command(1.0, 0.0, SLOW, STOP, SLOW).linear_x == \
        pytest.approx(1.0)
    # At stop_distance -> zero speed.
    assert filter_command(1.0, 0.0, STOP, STOP, SLOW).linear_x == \
        pytest.approx(0.0)


def test_slow_zone_leaves_reverse_unchanged():
    rev = filter_command(-0.8, 0.0, 0.75, STOP, SLOW)
    assert rev.linear_x == pytest.approx(-0.8)


def test_far_or_no_obstacle_passes_through():
    far = filter_command(0.9, -0.4, 5.0, STOP, SLOW)
    assert far.linear_x == pytest.approx(0.9)
    assert far.angular_z == pytest.approx(-0.4)
    assert far.obstacle_detected is False

    none = filter_command(0.9, -0.4, None, STOP, SLOW)
    assert none.linear_x == pytest.approx(0.9)
    assert none.obstacle_detected is False


def test_stale_scan_fails_safe_zero_forward_rotation_allowed():
    fwd = filter_command(1.0, 0.6, 5.0, STOP, SLOW, scan_fresh=False)
    assert fwd.linear_x == pytest.approx(0.0)
    assert fwd.angular_z == pytest.approx(0.6)
    assert fwd.obstacle_detected is True

    # Fail-safe means no translation at all, even in reverse.
    rev = filter_command(-1.0, 0.6, None, STOP, SLOW, scan_fresh=False)
    assert rev.linear_x == pytest.approx(0.0)
    assert rev.angular_z == pytest.approx(0.6)
    assert rev.obstacle_detected is True


# --- validate_parameters -----------------------------------------------------

def test_validate_parameters_accepts_defaults():
    validate_parameters(0.5, 1.0, 30.0, 0.5)  # must not raise


@pytest.mark.parametrize('args', [
    (1.0, 1.0, 30.0, 0.5),       # stop == slow
    (1.5, 1.0, 30.0, 0.5),       # stop > slow
    (0.0, 1.0, 30.0, 0.5),       # zero stop
    (-0.1, 1.0, 30.0, 0.5),      # negative stop
    (0.5, -1.0, 30.0, 0.5),      # negative slow
    (0.5, 1.0, 0.0, 0.5),        # zero cone
    (0.5, 1.0, -30.0, 0.5),      # negative cone
    (0.5, 1.0, 200.0, 0.5),      # cone wider than 180 deg half-angle
    (0.5, 1.0, 30.0, 0.0),       # zero timeout
    (0.5, 1.0, 30.0, -0.5),      # negative timeout
    (float('nan'), 1.0, 30.0, 0.5),
    (0.5, float('inf'), 30.0, 0.5),
    (0.5, 1.0, float('nan'), 0.5),
    (0.5, 1.0, 30.0, float('inf')),
])
def test_validate_parameters_rejects_bad_values(args):
    with pytest.raises(ValueError):
        validate_parameters(*args)
