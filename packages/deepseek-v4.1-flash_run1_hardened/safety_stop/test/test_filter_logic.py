"""Unit tests for the pure filtering logic (no rclpy required)."""

import math

import pytest

from safety_stop.filter_logic import (
    assess_cone,
    closest_range_in_cone,
    CONE_BLIND,
    CONE_BLOCKED,
    cone_index_range,
    CONE_NO_COVERAGE,
    CONE_OK,
    filter_command,
    FilterConfig,
    scale_forward,
    STATE_BLIND,
    STATE_CLEAR,
    STATE_NO_SCAN,
    STATE_SLOW,
    STATE_STOP,
    validate_config,
)

CONFIG = FilterConfig(
    stop_distance=0.5,
    slow_distance=1.0,
    front_angle_deg=30.0,
    scan_timeout=0.5,
)


def make_scan(values, angle_min=-math.pi, angle_increment=None, range_min=0.05,
              range_max=10.0):
    """Build the plain tuple arguments used by closest_range_in_cone."""
    if angle_increment is None:
        angle_increment = (2.0 * math.pi) / len(values)
    return {
        'ranges': list(values),
        'angle_min': angle_min,
        'angle_increment': angle_increment,
        'range_min': range_min,
        'range_max': range_max,
    }


# --------------------------------------------------------------------- config
def test_default_config_is_valid():
    assert validate_config(0.5, 1.0, 30.0, 0.5) is None


@pytest.mark.parametrize('stop,slow', [(1.0, 1.0), (1.5, 1.0)])
def test_validate_rejects_stop_not_below_slow(stop, slow):
    reason = validate_config(stop, slow, 30.0, 0.5)
    assert reason is not None
    assert 'stop_distance' in reason


@pytest.mark.parametrize('stop,slow,angle,timeout', [
    (0.0, 1.0, 30.0, 0.5),
    (0.5, -1.0, 30.0, 0.5),
    (0.5, 1.0, 0.0, 0.5),
    (0.5, 1.0, 30.0, 0.0),
    (0.5, 1.0, 190.0, 0.5),
    (float('nan'), 1.0, 30.0, 0.5),
    (0.5, float('inf'), 30.0, 0.5),
])
def test_validate_rejects_bad_values(stop, slow, angle, timeout):
    assert validate_config(stop, slow, angle, timeout) is not None


# ------------------------------------------------------------------ cone index
def test_cone_index_range_full_scan():
    # 360 beams, 1 deg each, centred on 0: cone +/-30 deg -> indices 150..210
    inc = math.radians(1.0)
    lo, hi = cone_index_range(-math.pi, inc, 360, math.radians(30.0))
    assert lo == 150
    assert hi == 210


def test_cone_index_range_clipped_by_narrow_fov():
    # +/-20 deg FOV, 41 beams: cone +/-30 deg is only partially covered.
    inc = math.radians(1.0)
    lo, hi = cone_index_range(math.radians(-20.0), inc, 41, math.radians(30.0))
    assert lo == 0
    assert hi == 40


def test_cone_index_range_fov_away_from_front():
    # FOV from 60 to 120 deg: does not overlap the front cone at all.
    inc = math.radians(1.0)
    assert cone_index_range(math.radians(60.0), inc, 61, math.radians(30.0)) is None


def test_cone_index_range_negative_increment():
    # Same coverage but stored in reverse order (angle_min = +180 deg, inc < 0).
    inc = math.radians(-1.0)
    lo, hi = cone_index_range(math.radians(180.0), inc, 361, math.radians(30.0))
    assert lo == 150
    assert hi == 210
    angles = [math.radians(180.0) + inc * i for i in range(361)]
    assert angles[lo] <= math.radians(30.0) + 1e-9
    assert angles[hi] >= -math.radians(30.0) - 1e-9


def test_cone_index_range_degenerate_inputs():
    assert cone_index_range(-math.pi, 0.0, 10, math.radians(30)) is None
    assert cone_index_range(-math.pi, math.radians(1), 0, math.radians(30)) is None
    assert cone_index_range(float('nan'), math.radians(1), 10, math.radians(30)) is None


# --------------------------------------------------------------- closest range
def test_closest_range_picks_minimum_in_cone():
    ranges = [5.0] * 360
    ranges[180] = 0.4          # dead ahead
    ranges[0] = 0.1            # directly behind - must be ignored
    args = make_scan(ranges, angle_increment=math.radians(1.0))
    assert closest_range_in_cone(front_angle_deg=30.0, **args) == pytest.approx(0.4)


def test_closest_range_ignores_nan_and_inf():
    ranges = [2.0] * 360
    ranges[175] = float('nan')
    ranges[180] = float('inf')
    ranges[185] = float('-inf')
    args = make_scan(ranges, angle_increment=math.radians(1.0))
    assert closest_range_in_cone(front_angle_deg=30.0, **args) == pytest.approx(2.0)


def test_closest_range_respects_range_limits():
    ranges = [3.0] * 360
    ranges[180] = 0.01    # below range_min -> invalid
    ranges[170] = 50.0    # above range_max -> invalid
    args = make_scan(ranges, angle_increment=math.radians(1.0),
                     range_min=0.05, range_max=10.0)
    assert closest_range_in_cone(front_angle_deg=30.0, **args) == pytest.approx(3.0)


def test_closest_range_returns_none_when_cone_empty():
    ranges = [float('nan')] * 360
    args = make_scan(ranges, angle_increment=math.radians(1.0))
    assert closest_range_in_cone(front_angle_deg=30.0, **args) is None


def test_closest_range_partial_cone_coverage():
    # FOV +/-10 deg, obstacle at +25 deg is outside the scan -> not seen.
    ranges = [2.0] * 21
    args = make_scan(ranges, angle_min=math.radians(-10.0),
                     angle_increment=math.radians(1.0))
    assert closest_range_in_cone(front_angle_deg=30.0, **args) == pytest.approx(2.0)


def test_closest_range_cone_outside_fov():
    ranges = [0.2] * 61
    args = make_scan(ranges, angle_min=math.radians(60.0),
                     angle_increment=math.radians(1.0))
    assert closest_range_in_cone(front_angle_deg=30.0, **args) is None


# ------------------------------------------------------------------- scaling
def test_scale_forward_at_boundaries():
    assert scale_forward(1.0, 0.5, CONFIG) == pytest.approx(0.0)
    assert scale_forward(1.0, 1.0, CONFIG) == pytest.approx(1.0)
    assert scale_forward(1.0, 0.75, CONFIG) == pytest.approx(0.5)


def test_scale_forward_leaves_reverse_untouched():
    assert scale_forward(-0.3, 0.6, CONFIG) == pytest.approx(-0.3)


# -------------------------------------------------------------- filter policy
def test_stop_state_clamps_forward_but_keeps_rotation():
    result = filter_command(0.5, 1.2, 0.3, CONFIG)
    assert result.state == STATE_STOP
    assert result.linear_x == 0.0
    assert result.angular_z == pytest.approx(1.2)
    assert result.obstacle_detected is True


def test_stop_state_allows_reversing():
    result = filter_command(-0.4, 0.0, 0.2, CONFIG)
    assert result.state == STATE_STOP
    assert result.linear_x == pytest.approx(-0.4)
    assert result.obstacle_detected is True


def test_slow_state_scales_linearly():
    result = filter_command(0.6, 0.3, 0.75, CONFIG)
    assert result.state == STATE_SLOW
    assert result.linear_x == pytest.approx(0.3)
    assert result.angular_z == pytest.approx(0.3)
    assert result.obstacle_detected is False


def test_slow_state_does_not_increase_reverse():
    result = filter_command(-0.5, 0.0, 0.6, CONFIG)
    assert result.state == STATE_SLOW
    assert result.linear_x == pytest.approx(-0.5)


def test_clear_state_passes_command_through():
    result = filter_command(0.7, -0.4, 2.5, CONFIG)
    assert result.state == STATE_CLEAR
    assert result.linear_x == pytest.approx(0.7)
    assert result.angular_z == pytest.approx(-0.4)
    assert result.obstacle_detected is False


def test_no_scan_fails_safe_but_allows_rotation():
    result = filter_command(0.5, 0.8, None, CONFIG, scan_fresh=False)
    assert result.state == STATE_NO_SCAN
    assert result.linear_x == 0.0
    assert result.angular_z == pytest.approx(0.8)
    assert result.obstacle_detected is False


def test_no_scan_allows_reverse():
    result = filter_command(-0.3, 0.0, None, CONFIG, scan_fresh=False)
    assert result.state == STATE_NO_SCAN
    assert result.linear_x == pytest.approx(-0.3)


def test_unknown_distance_passes_through():
    result = filter_command(0.5, 0.1, None, CONFIG, scan_fresh=True)
    assert result.state == STATE_CLEAR
    assert result.linear_x == pytest.approx(0.5)
    assert result.obstacle_detected is False


def _assess(ranges, cfg=CONFIG, **kw):
    args = make_scan(ranges, angle_increment=math.radians(1.0), **kw)
    return assess_cone(config=cfg, **args)


# ----------------------------------------------- fix 1: too-close readings
def test_neg_inf_beams_block():
    ranges = [5.0] * 360
    for i in (178, 180, 182):
        ranges[i] = float('-inf')
    a = _assess(ranges)
    assert a.status == CONE_BLOCKED
    assert a.closest == 0.0
    assert filter_command(0.5, 0.2, a.closest, CONFIG).state == STATE_STOP


def test_below_range_min_beams_block():
    ranges = [5.0] * 360
    for i in range(175, 186):
        ranges[i] = 0.01            # below range_min=0.05
    assert _assess(ranges).status == CONE_BLOCKED


def test_single_noisy_close_beam_ignored():
    ranges = [5.0] * 360
    ranges[180] = 0.01
    ranges[170] = float('-inf')     # 2 close beams < min_close_beams=3
    a = _assess(ranges)
    assert a.status == CONE_OK
    assert a.closest == pytest.approx(5.0)


def test_below_min_can_be_disabled():
    cfg = FilterConfig(below_min_is_obstacle=False)
    ranges = [5.0] * 360
    for i in range(175, 186):
        ranges[i] = 0.0             # driver reports 0.0 for "no return"
    a = _assess(ranges, cfg)
    assert a.status == CONE_OK
    assert a.closest == pytest.approx(5.0)


def test_min_close_beams_capped_by_cone_size():
    # Narrow cone with only 3 beams; requirement of 10 is capped at 3.
    cfg = FilterConfig(front_angle_deg=1.0, min_close_beams=10)
    ranges = [5.0] * 360
    for i in (179, 180, 181):
        ranges[i] = float('-inf')
    assert _assess(ranges, cfg).status == CONE_BLOCKED


# -------------------------------------------------- fix 2: blind sensor
def test_all_nan_is_blind_and_stops():
    a = _assess([float('nan')] * 360)
    assert a.status == CONE_BLIND
    r = filter_command(0.5, 0.4, a.closest, CONFIG, blind=True)
    assert r.state == STATE_BLIND
    assert r.linear_x == 0.0
    assert r.angular_z == pytest.approx(0.4)
    assert r.obstacle_detected is True


def test_blind_allows_reverse():
    r = filter_command(-0.3, 0.0, None, CONFIG, blind=True)
    assert r.linear_x == pytest.approx(-0.3)


def test_mostly_nan_is_blind():
    ranges = [5.0] * 360
    for i in range(150, 211):        # whole cone
        ranges[i] = float('nan')
    for i in range(150, 170):        # 20 of 61 usable (< 50%)
        ranges[i] = 3.0
    assert _assess(ranges).status == CONE_BLIND


def test_some_nan_is_tolerated():
    ranges = [5.0] * 360
    for i in range(150, 170):        # 20 of 61 NaN (> 50% usable)
        ranges[i] = float('nan')
    a = _assess(ranges)
    assert a.status == CONE_OK
    assert a.closest == pytest.approx(5.0)


def test_all_pos_inf_is_free_space_not_blind():
    a = _assess([float('inf')] * 360)
    assert a.status == CONE_OK
    assert a.closest is None
    r = filter_command(0.5, 0.0, a.closest, CONFIG)
    assert r.state == STATE_CLEAR
    assert r.linear_x == pytest.approx(0.5)


def test_above_range_max_is_free_space():
    a = _assess([50.0] * 360)
    assert a.status == CONE_OK
    assert a.closest is None


def test_no_coverage_reported():
    ranges = [0.2] * 61
    args = make_scan(ranges, angle_min=math.radians(60.0),
                     angle_increment=math.radians(1.0))
    assert assess_cone(config=CONFIG, **args).status == CONE_NO_COVERAGE


def test_zero_to_two_pi_scan_sees_right_half_of_cone():
    # Regression: lidars reporting 0..2*pi put the right half of the front
    # cone at the END of the array (330..359 deg).
    ranges = [5.0] * 360
    ranges[355] = 0.3                # 5 deg to the right of straight ahead
    args = make_scan(ranges, angle_min=0.0, angle_increment=math.radians(1.0))
    a = assess_cone(config=CONFIG, **args)
    assert a.status == CONE_OK
    assert a.closest == pytest.approx(0.3)
    assert a.total_beams == 61       # 0..30 and 330..359


def test_zero_to_two_pi_scan_ignores_behind():
    ranges = [5.0] * 360
    ranges[180] = 0.3
    args = make_scan(ranges, angle_min=0.0, angle_increment=math.radians(1.0))
    assert assess_cone(config=CONFIG, **args).closest == pytest.approx(5.0)


@pytest.mark.parametrize('kw', [
    {'min_close_beams': 0},
    {'min_valid_ratio': 1.5},
    {'min_valid_ratio': -0.1},
    {'below_min_is_obstacle': 'yes'},
])
def test_validate_rejects_bad_new_params(kw):
    assert validate_config(0.5, 1.0, 30.0, 0.5, **kw) is not None


def test_config_changes_take_effect_immediately():
    tight = FilterConfig(stop_distance=0.2, slow_distance=0.4,
                         front_angle_deg=10.0, scan_timeout=0.5)
    assert filter_command(0.5, 0.0, 0.3, CONFIG).state == STATE_STOP
    assert filter_command(0.5, 0.0, 0.3, tight).state == STATE_SLOW
