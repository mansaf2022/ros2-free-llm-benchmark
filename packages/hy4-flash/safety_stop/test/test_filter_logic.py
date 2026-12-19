"""Unit tests for the pure filtering logic (no ROS runtime needed)."""

import math

import pytest

from safety_stop.filter_logic import (
    closest_front_distance,
    filter_command,
    is_scan_stale,
    validate_parameters,
)


D2R = math.pi / 180.0


class FakeScan:
    """Minimal stand-in for a sensor_msgs/LaserScan."""

    def __init__(self, angle_min, angle_max, angle_increment, ranges,
                 range_min=0.0, range_max=10.0):
        self.angle_min = angle_min
        self.angle_max = angle_max
        self.angle_increment = angle_increment
        self.ranges = ranges
        self.range_min = range_min
        self.range_max = range_max


def make_scan(ranges, start_deg=-30.0, step_deg=10.0,
              range_min=0.0, range_max=10.0):
    return FakeScan(
        angle_min=start_deg * D2R,
        angle_max=(start_deg + step_deg * (len(ranges) - 1)) * D2R,
        angle_increment=step_deg * D2R,
        ranges=ranges,
        range_min=range_min,
        range_max=range_max,
    )


# --- closest_front_distance -------------------------------------------------

def test_picks_nearest_valid_beam_in_front_cone():
    # angles: -30, -20, -10, 0, 10, 20, 30 deg
    scan = make_scan([2.0, 1.2, 0.8, 0.3, 0.9, 1.5, 2.0])
    assert closest_front_distance(scan, 30.0) == pytest.approx(0.3)


def test_ignores_nan_inf_and_out_of_range_readings():
    scan = make_scan([float('nan'), float('inf'), -1.0, 20.0, 0.6, 0.7, 0.8],
                     range_min=0.05, range_max=10.0)
    assert closest_front_distance(scan, 30.0) == pytest.approx(0.6)


def test_ignores_beams_outside_front_cone():
    # -40 .. +40 deg: the close readings at +/-40 deg are outside the cone.
    scan = make_scan([0.05, 1.7, 1.8, 2.0, 2.2, 2.0, 1.8, 1.7, 0.05],
                     start_deg=-40.0, step_deg=10.0)
    assert closest_front_distance(scan, 30.0) == pytest.approx(1.7)


def test_handles_partially_covering_scan():
    # Scan only covers -10..+10 deg, i.e. not the whole +/-30 deg cone.
    scan = make_scan([1.0, 0.4, 1.0], start_deg=-10.0, step_deg=10.0)
    assert closest_front_distance(scan, 30.0) == pytest.approx(0.4)


def test_handles_wrapped_angles_near_2pi():
    scan = FakeScan(
        angle_min=350.0 * D2R, angle_max=370.0 * D2R,
        angle_increment=5.0 * D2R,
        ranges=[3.0, 2.0, 0.45, 2.0, 3.0],
    )
    assert closest_front_distance(scan, 30.0) == pytest.approx(0.45)


def test_returns_none_when_nothing_valid():
    scan = make_scan([float('nan'), float('inf'), 99.0, 0.01, 99.0,
                      float('inf'), float('nan')], range_min=0.1, range_max=10.0)
    assert closest_front_distance(scan, 30.0) is None


def test_empty_ranges_returns_none():
    assert closest_front_distance(make_scan([]), 30.0) is None


# --- filter_command ---------------------------------------------------------

def test_stop_zone_clamps_forward_speed_and_flags_obstacle():
    x, z, obstacle = filter_command(1.0, 0.2, 0.3, 0.5, 1.0)
    assert x == 0.0
    assert z == pytest.approx(0.2)
    assert obstacle is True


def test_stop_zone_still_allows_reversing():
    x, z, obstacle = filter_command(-0.6, -0.1, 0.2, 0.5, 1.0)
    assert x == pytest.approx(-0.6)
    assert z == pytest.approx(-0.1)
    assert obstacle is True


def test_slow_zone_scales_positive_speed_linearly():
    # Halfway between 0.5 and 1.0 -> half speed.
    x, z, obstacle = filter_command(0.8, 0.1, 0.75, 0.5, 1.0)
    assert x == pytest.approx(0.4)
    assert z == pytest.approx(0.1)
    assert obstacle is False


def test_slow_zone_boundaries():
    assert filter_command(0.8, 0.0, 0.5, 0.5, 1.0)[0] == pytest.approx(0.0)
    assert filter_command(0.8, 0.0, 1.0, 0.5, 1.0)[0] == pytest.approx(0.8)


def test_slow_zone_leaves_reversing_untouched():
    assert filter_command(-0.6, 0.0, 0.7, 0.5, 1.0)[0] == pytest.approx(-0.6)


def test_clear_path_passes_command_through():
    x, z, obstacle = filter_command(0.9, -0.3, 1.6, 0.5, 1.0)
    assert x == pytest.approx(0.9)
    assert z == pytest.approx(-0.3)
    assert obstacle is False


def test_none_distance_passes_command_through():
    assert filter_command(0.9, 0.1, None, 0.5, 1.0) == (0.9, 0.1, False)


# --- is_scan_stale ----------------------------------------------------------

def test_scan_stale_without_any_scan():
    assert is_scan_stale(None, 10.0, 0.5) is True


def test_scan_stale_after_timeout():
    assert is_scan_stale(10.0, 10.6, 0.5) is True


def test_scan_fresh_within_timeout():
    assert is_scan_stale(10.0, 10.4, 0.5) is False


# --- validate_parameters ----------------------------------------------------

def test_valid_parameters_accepted():
    validate_parameters(0.5, 1.0, 30.0, 0.5)


def test_rejects_non_positive_values():
    with pytest.raises(ValueError):
        validate_parameters(0.0, 1.0, 30.0, 0.5)
    with pytest.raises(ValueError):
        validate_parameters(0.5, 0.0, 30.0, 0.5)
    with pytest.raises(ValueError):
        validate_parameters(0.5, 1.0, -1.0, 0.5)
    with pytest.raises(ValueError):
        validate_parameters(0.5, 1.0, 30.0, 0.0)


def test_rejects_stop_not_less_than_slow():
    with pytest.raises(ValueError):
        validate_parameters(1.0, 1.0, 30.0, 0.5)
    with pytest.raises(ValueError):
        validate_parameters(1.2, 1.0, 30.0, 0.5)
