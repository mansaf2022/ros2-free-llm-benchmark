# safety_stop

A small ROS 2 Jazzy (Python, `ament_python`) package providing the
`obstacle_stop` node: a **safety filter** that sits between a velocity planner
and the robot base controller and prevents the robot from driving forward into
an obstacle seen by a 2D LiDAR.

```
/cmd_vel_in ──►  obstacle_stop  ──► /cmd_vel
                    ▲
                 /scan  (sensor_msgs/LaserScan)
                    │
                    └──► /obstacle_detected (std_msgs/Bool)
```

## Interfaces

| Direction | Topic | Type | Notes |
|---|---|---|---|
| subscribe | `/scan` | `sensor_msgs/msg/LaserScan` | obstacle source, sensor-data QoS |
| subscribe | `/cmd_vel_in` | `geometry_msgs/msg/Twist` | raw command from the planner |
| publish | `/cmd_vel` | `geometry_msgs/msg/Twist` | filtered command, published once per `/cmd_vel_in` |
| publish | `/obstacle_detected` | `std_msgs/msg/Bool` | `true` while the front cone is blocked; also updated on every scan |

## Parameters

| Name | Type | Default | Meaning |
|---|---|---|---|
| `stop_distance` | double | `0.5` | hard stop radius [m] |
| `slow_distance` | double | `1.0` | start of the slowdown ramp [m] |
| `front_angle_deg` | double | `30.0` | **half**-angle of the front cone centred on `0 rad` [deg] |
| `scan_timeout` | double | `0.5` | max age of the last `/scan` before failing safe [s] |
| `below_min_is_obstacle` | bool | `true` | treat finite readings below `range_min` as "too close to measure". Set `false` for drivers that report `0.0` for "no return" |
| `min_close_beams` | int | `3` | number of too-close beams (`-inf` / below `range_min`) in the cone needed to stop; filters single-beam noise (capped at the cone's beam count) |
| `min_valid_ratio` | double | `0.5` | fraction of cone beams that must be usable (not `NaN`); below this the sensor is considered blind and forward motion is blocked |

All parameters are declared at start-up and can be changed while the node runs:

```bash
ros2 param set /obstacle_stop stop_distance 0.35
ros2 param set /obstacle_stop slow_distance 0.9
ros2 param set /obstacle_stop front_angle_deg 20.0
ros2 param set /obstacle_stop scan_timeout 1.0
```

Validation runs in an `on_set_parameters` callback, so bad values are rejected
at the service call (the parameter keeps its old value and the reason is
returned to the caller):

* every value must be a finite number and strictly positive;
* `stop_distance` must be strictly smaller than `slow_distance`;
* `front_angle_deg` must be `<= 180`.

## How the decision is made

On every `/scan` the node scans only the beams whose angle lies inside the front
cone, i.e. `-front_angle_deg .. +front_angle_deg` around `0 rad` (REP-103: `0` is
straight ahead). Each beam is classified following
[REP-117](https://www.ros.org/reps/rep-0117.html):

| Reading | Meaning | Treated as |
|---|---|---|
| `NaN` | measurement error | unusable |
| `+inf` or `> range_max` | nothing within range | usable, free space |
| `-inf` | object too close to measure | usable, **too close** |
| finite `< range_min` | usually too close (some drivers: noise) | **too close** if `below_min_is_obstacle`, else unusable |
| anything else | a real distance | usable, candidate for `closest` |

The cone then gets one of four statuses (checked in this order):

1. **no coverage** – the scan's field of view does not overlap the cone at all
   (mounting / `angle_min` / `angle_max` problem). Forward motion is
   **blocked** and an ERROR is logged on each transition.
2. **blind** – fewer than `min_valid_ratio` of the cone's beams are usable
   (sensor covered, dirty, or failing). Forward motion is **blocked**.
3. **blocked** – at least `min_close_beams` beams are too close to measure
   (an object pressed against the sensor). Treated as an obstacle at `0 m`.
4. **ok** – `closest` is the nearest real distance, or "none" if every usable
   beam reports free space (e.g. an open room with a short-range lidar).

The node recovers automatically as soon as the cone is readable again.

The cone is **intersected with the scan's own field of view** (`angle_min` ..
`angle_max` computed from `angle_min + angle_increment * (n - 1)`), so a scan
that does not cover the whole cone still uses the beams it does have. Negative
`angle_increment` is handled too.

**Check your driver before deploying:** cover the lidar with your hand, then
point it at open space, and run `ros2 topic echo /scan --once` each time. If
your driver reports `0.0` for "no return", set `below_min_is_obstacle:=false`;
if it reports `NaN` for open space, lower `min_valid_ratio` accordingly.

Then, each time a `/cmd_vel_in` message arrives, the pure function
`filter_command()` decides:

| Condition | `linear.x` | `angular.z` | `obstacle_detected` |
|---|---|---|---|
| no `/scan` within `scan_timeout` | forward part forced to `<= 0` (reversing allowed) | passed through | `false` |
| cone **blind** or **no coverage** | forward part forced to `<= 0` (reversing allowed) | passed through | `true` |
| `closest < stop_distance` | clamped to `<= 0` (reversing allowed) | passed through | `true` |
| `stop_distance <= closest < slow_distance` | positive part scaled linearly: `0` at `stop_distance` → full at `slow_distance` | passed through | `false` |
| `closest >= slow_distance` or all free space | unchanged | unchanged | `false` |

Reversing (`linear.x <= 0`) is never scaled or clamped — the node only guards
the forward direction, so a stuck robot can always back out. `linear.y`,
`linear.z` and `angular.x/y` are copied through unchanged.

The stale-scan check uses the node clock and the *reception* time of the last
scan, not the `header.stamp`, so a driver that publishes old timestamps does not
trip the fail-safe.

## Layout

```
safety_stop/
├── safety_stop/
│   ├── filter_logic.py    # pure logic: no rclpy, fully unit tested
│   └── obstacle_stop.py   # rclpy node, thin wrapper around filter_logic
├── test/test_filter_logic.py
├── resource/safety_stop
├── package.xml
├── setup.cfg
└── setup.py
```

Keeping the maths in `filter_logic.py` means the behaviour can be tested with
plain pytest, with no ROS graph, no executor and no messages involved.

## Build and run

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select safety_stop
source install/setup.bash
ros2 run safety_stop obstacle_stop
```

With parameters:

```bash
ros2 run safety_stop obstacle_stop --ros-args \
  -p stop_distance:=0.4 -p slow_distance:=0.8 -p front_angle_deg:=25.0
```

Quick manual check (obstacle at 0.3 m straight ahead):

```bash
ros2 topic pub -1 /scan sensor_msgs/msg/LaserScan \
  "{angle_min: -0.1, angle_max: 0.1, angle_increment: 0.1, range_min: 0.05, range_max: 10.0, ranges: [1.0, 1.0, 0.3]}"
ros2 topic pub -1 /cmd_vel_in geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
ros2 topic echo /cmd_vel --once    # linear.x is 0.0
ros2 topic echo /obstacle_detected --once   # data: true
```

## Tests

```bash
colcon test --packages-select safety_stop
colcon test-result --verbose
# or, directly:
python3 -m pytest src/safety_stop/test -v
```

The tests cover the cone index computation (full scan, clipped field of view,
negative increment, cone outside the FOV), invalid beam filtering (`NaN`, `inf`,
range limits), the three motion states, reversing, the stale-scan fail-safe and
parameter validation.

## Limitations

* Single-beam 2D LiDAR only; no filtering of the scan by height or footprint.
* The robot is treated as a point — no inflation of `stop_distance` for the
  chassis half-width, so pick a value that already includes the footprint.
* Only forward motion is protected; side/back sensors are out of scope.
* The filter is not a certified safety function; it is a best-effort software
  guard, not a replacement for a hardware e-stop or a safety-rated scanner.
