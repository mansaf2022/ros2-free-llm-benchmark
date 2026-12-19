# safety_stop

A ROS 2 (Jazzy) safety filter for a mobile robot. It sits between a velocity
source (teleoperation, navigation, …) and the robot driver, and slows or
blocks forward motion when a `LaserScan` obstacle is close in front.

## Node: `obstacle_stop`

| Direction | Topic | Type | Notes |
|---|---|---|---|
| subscribe | `/scan` | `sensor_msgs/LaserScan` | sensor-data QoS |
| subscribe | `/cmd_vel_in` | `geometry_msgs/Twist` | unfiltered command |
| publish | `/cmd_vel` | `geometry_msgs/Twist` | filtered command, one per `/cmd_vel_in` |
| publish | `/obstacle_detected` | `std_msgs/Bool` | `true` when stopped / failed safe |

Only `linear.x` is ever modified. `linear.y/z`, `angular.x/y` and
`angular.z` always pass through unchanged.

### How it works

1. On every `/scan`, the closest *valid* range inside a front cone is found:
   - the cone is centred on 0 rad (straight ahead) with half-angle
     `front_angle_deg`;
   - beam angles are wrapped to `[-π, π)`, so 0–360° scans work;
   - the beam spacing comes from `angle_increment` when usable, otherwise
     from `angle_max`/`angle_min` and the number of beams;
   - NaN, ±inf and ranges outside `[range_min, range_max]` are ignored;
   - scans covering only part of the cone are fine — only the covered part
     is considered (`None` if no valid beam falls in the cone).
2. On every `/cmd_vel_in`, one filtered `/cmd_vel` (and one
   `/obstacle_detected`) is published:
   - **closest < `stop_distance`** — forward motion clamped to
     `linear.x ≤ 0` (reversing still allowed), rotation passes through,
     `obstacle_detected = true`.
   - **`stop_distance` ≤ closest < `slow_distance`** — a positive
     `linear.x` is scaled linearly from 0 at `stop_distance` to full speed
     at `slow_distance`; reversing is unchanged; flag `false`.
   - **otherwise** (far obstacle, or no valid beam in the cone) — command
     passes through unchanged; flag `false`.
3. **Fail safe:** if no `/scan` has arrived within `scan_timeout` seconds,
   the output is `linear.x = 0.0` exactly (rotation still allowed),
   `obstacle_detected = true`, and a warning is logged throttled to once
   every 2 s. This also covers “no scan ever received”.

The filtering rules live in `safety_stop/filtering.py`
(`closest_front_range`, `filter_command`, `validate_parameters`), which has
no rclpy dependency and is unit-tested in `test/test_filtering.py`.

### Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `stop_distance` | `0.5` | metres; closer than this in front ⇒ no forward motion |
| `slow_distance` | `1.0` | metres; between this and `stop_distance` speed ramps linearly |
| `front_angle_deg` | `30.0` | half-angle of the front cone, degrees |
| `scan_timeout` | `0.5` | seconds without `/scan` before failing safe |

All parameters are declared with those defaults, can be changed at runtime,
and are validated on start-up and on every change: all must be finite and
positive, `stop_distance < slow_distance`, and `front_angle_deg ≤ 180`.
Invalid runtime sets are rejected with a reason (use `ros2 param set`).

```bash
ros2 param set /obstacle_stop stop_distance 0.3
ros2 param get /obstacle_stop slow_distance
```

## Build and run

```bash
cd <workspace>                       # folder containing src/
colcon build --symlink-install
source install/setup.bash
ros2 run safety_stop obstacle_stop
```

Example with parameters on the command line:

```bash
ros2 run safety_stop obstacle_stop --ros-args \
  -p stop_distance:=0.5 -p slow_distance:=1.2 \
  -p front_angle_deg:=25.0 -p scan_timeout:=0.5
```

Quick manual check (two extra terminals, after sourcing the workspace):

```bash
# terminal 1: node (above). terminal 2: fake a close obstacle + joystick cmd
ros2 topic pub -r 10 /scan sensor_msgs/msg/LaserScan \
  "{header: {frame_id: 'laser'}, angle_min: -0.5, angle_max: 0.5, \
    angle_increment: 0.1, range_min: 0.1, range_max: 5.0, \
    ranges: [3.0, 3.0, 3.0, 3.0, 3.0, 0.3, 3.0, 3.0, 3.0, 3.0, 3.0]}"
ros2 topic pub -r 2 /cmd_vel_in geometry_msgs/msg/Twist \
  "{linear: {x: 1.0}, angular: {z: 0.2}}"
ros2 topic echo /cmd_vel          # expect linear.x = 0.0, angular.z = 0.2
ros2 topic echo /obstacle_detected   # expect true
```

## Tests

```bash
colcon test --packages-select safety_stop
colcon test-result --verbose
# or directly, without a ROS graph:
pytest test/test_filtering.py
```
