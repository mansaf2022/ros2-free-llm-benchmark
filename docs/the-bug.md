# The 0..2π blind spot

![lidar bug](../images/lidar_bug.png)

## What happened

DeepSeek V4.1 Flash (run 1) worked out which beams were inside the front cone by turning
the cone limits into array **indices**. It did that by clipping the cone (−30°…+30°) to
the scan's own angle range:

```python
# Original run-1 code (abridged), safety_stop/filter_logic.py
scan_lo = angle_min
scan_hi = angle_min + angle_increment * (num_ranges - 1)
fov_lo, fov_hi = min(scan_lo, scan_hi), max(scan_lo, scan_hi)

lo = max(-half_angle, fov_lo)     # with angle_min = 0:  max(-30°, 0°)   = 0°
hi = min(half_angle, fov_hi)      #                      min(+30°, 360°) = 30°
# -> only indices for 0°..30° are checked; 330°..360° (= -30°..0°) never are
```

That works when the driver reports angles from −π to +π, which is what the model's own
tests used. `LaserScan` allows other layouts, though, and some 360° lidar drivers
report angles from **0 to 2π** instead (check yours, see below). In that layout the right half of the front cone (−30°…0°) sits at the **end** of
the array (330°…360°), and the clipping throws it away. An obstacle 5° to the right of
straight ahead was never seen, and the robot kept driving.

## Why it was missed

- The run passed **all 34** of its own tests (32 logic tests + 2 lint tests).
- It also passed the first version of the independent harness (9 checks), because that
  harness only generated −π…+π scans too.
- The bug only showed up when the harness was extended with other `LaserScan` layouts
  (0…2π, negative `angle_increment`).

The model wrote the code *and* the tests, so both shared the same assumption about how
scans are laid out. An independent test with different sensor data was what caught it.

## The fix

Work per beam: compute each beam's angle, wrap it to [−π, π], and test it against the cone.

```python
def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))

def cone_indices(angle_min, angle_increment, num_ranges, half_angle):
    return [i for i in range(num_ranges)
            if abs(wrap_angle(angle_min + angle_increment * i)) <= half_angle + 1e-9]
```

This handles 0…2π scans, negative increments and partial coverage the same way. The
other three runs (Hy4 Flash, Muse Ember 1.1, DeepSeek run 2) already did it per beam and
passed all hidden edge cases. The fix is in
[`packages/deepseek-v4.1-flash_run1_hardened`](../packages/deepseek-v4.1-flash_run1_hardened),
with regression tests `test_zero_to_two_pi_scan_*`.

## Check your own driver

```bash
ros2 topic echo /scan --once --field angle_min
ros2 topic echo /scan --once --field angle_max
ros2 topic echo /scan --once --field angle_increment
```

If `angle_min` is `0.0` and `angle_max` is about `6.28`, your driver uses the 0…2π layout.
