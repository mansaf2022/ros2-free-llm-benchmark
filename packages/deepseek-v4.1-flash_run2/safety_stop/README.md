# safety_stop

A small, well-behaved **safety filter** for a differential-drive style mobile
robot in ROS 2 (Jazzy). It sits between whatever produces velocity commands
(Nav2, a joystick teleop, your own script) and the base driver, and makes sure
the robot cannot drive *forward* into something in front of it.

```
 /cmd_vel_in  ──►  ┌───────────────┐  ──►  /cmd_vel
                   │ obstacle_stop │
 /scan        ──►  └───────────────┘  ──►  /obstacle_detected
```

## Node: `obstacle_stop`

| Direction | Topic | Type | Meaning |
|---|---|---|---|
| subscribes | `/scan` | `sensor_msgs/LaserScan` | 2D lidar used for obstacle checking |
| subscribes | `/cmd_vel_in` | `geometry_msgs/Twist` | requested velocity |
| publishes | `/cmd_vel` | `geometry_msgs/Twist` | filtered velocity (one message per input command) |
| publishes | `/obstacle_detected` | `std_msgs/Bool` | `true` when the front cone is closer than `slow_distance` (or the scan is missing/stale) |

Only `linear.x` and `angular.z` are interpreted; every other field of the
incoming `Twist` is copied through untouched.

### Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `stop_distance` | `0.5` m | below this distance forward motion is blocked |
| `slow_distance` | `1.0` m | below this distance forward speed is scaled down |
| `front_angle_deg` | `30.0` | **half**-angle of the front cone centred on 0 rad |
| `scan_timeout` | `0.5` s | a scan older than this makes the node fail safe |

All four are declared with those defaults and can be changed at runtime:

```bash
ros2 param set /obstacle_stop stop_distance 0.35
ros2 param set /obstacle_stop slow_distance 0.80
ros2 param set /obstacle_stop front_angle_deg 45.0
ros2 param set /obstacle_stop scan_timeout 1.0
```

Every change is validated **before** it is applied:

* all values must be finite numbers and strictly positive;
* `stop_distance` must be strictly smaller than `slow_distance`;
* `front_angle_deg` must be `<= 180`.

An invalid request is rejected (`ros2 param set` reports `Setting parameter
failed: ...`), a warning is logged, and the node keeps running with its previous
values. Example: setting `stop_distance = 2.0` while `slow_distance = 1.0`
fails because the stop zone would swallow the slow zone.

## How the filter works

### 1. Reduce the scan to one number: the closest front range

For every ray `i` of the incoming `LaserScan`:

* its angle is `angle_min + i * angle_increment`, wrapped into `[-pi, pi)`;
* the ray counts only if `|angle| <= front_angle_deg` (the front cone);
* the value counts only if it is **finite** (NaN and `+/-inf` are dropped) and
  within `[range_min, range_max]`.

The minimum of all surviving values is the "closest front obstacle". Scans that
do **not** cover the whole cone (a 180° lidar, a scan that starts at 0 rad, a
cone pointing off the end of the scan, ...) are handled naturally: only the
rays that actually exist are examined, and the node logs a throttled warning
when the scan covers less than 99 % of the requested cone. The geometry is done
on ray angles, not on array indices, so nothing is assumed about the array
layout.

### 2. Apply the policy to each incoming command

Let `r` be that closest range. On every `/cmd_vel_in` message:

| Situation | `linear.x` | `angular.z` | `/obstacle_detected` |
|---|---|---|---|
| `r < stop_distance` | clamped to `<= 0` — i.e. forward motion is set to `0`, reversing is still allowed | passed through | `true` |
| `stop_distance <= r < slow_distance` | positive values scaled linearly by `(r - stop) / (slow - stop)`, so `0` at `stop_distance` and full speed at `slow_distance`; negative values untouched | passed through | `true` |
| `r >= slow_distance` | unchanged | unchanged | `false` |
| no valid return in the cone (fresh scan) | unchanged | unchanged | `false` |
| **no scan within `scan_timeout`** | forward motion forced to `0`, reversing allowed | passed through | `true` |

Two details worth knowing:

* Blocking forward motion is done by clamping, not by zeroing, so a command that
  already asks to reverse (`linear.x < 0`) is never modified — the robot can
  always back away from an obstacle. Rotation is always allowed, so the robot can
  turn away instead of getting stuck.
* Non-finite values in the incoming command (`NaN`, `inf`) are neutralised to
  `0` so a broken publisher cannot drive the base.

The filtered command is published on `/cmd_vel` once per received `/cmd_vel_in`
message (the node is a pure pass-through in time, it does not generate its own
commands). If no publisher ever sends `/cmd_vel_in`, nothing is published —
put a `cmd_vel` watchdog in your base driver if you need one.

### 3. Fail safe

The age of the last scan is measured with a monotonic clock at the moment a
command arrives. If it is older than `scan_timeout`, or no scan has arrived at
all, the command is treated as blind: forward motion is blocked (rotation and
reversing still allowed) and a throttled warning is logged
(`no /scan within 0.50 s - failing safe`). Throttling keeps the console usable
when commands arrive at 20 Hz.

## Code layout

```
safety_stop/
├── safety_stop/
│   ├── filter_logic.py   # pure logic, no rclpy — unit tested
│   └── obstacle_stop.py  # the ROS 2 node (thin wrapper)
├── test/
│   ├── conftest.py
│   ├── test_filter_logic.py  # pytest, runs without ROS
│   └── test_node_smoke.py    # imports/constructs the node (skipped without rclpy)
├── package.xml
└── setup.py
```

All decision making lives in `filter_logic.py` as plain functions
(`min_range_in_cone`, `filter_twist`, `validate_params`, `slow_scale`,
`scan_is_fresh`), so it can be tested without a ROS graph. The node only wires
topics, parameters and logging to those functions.

## Build and test

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select safety_stop
source install/setup.bash
colcon test --packages-select safety_stop
colcon test-result --verbose
```

The unit tests can also be run directly, with no ROS sourced at all:

```bash
cd src/safety_stop
python3 -m pytest test/test_filter_logic.py -v
```

## Try it by hand

```bash
# terminal 1
ros2 run safety_stop obstacle_stop

# terminal 2 - a coarse 32-ray scan, -1.57..+1.57 rad, with a 0.3 m return
# at index 15 (angle -0.07 rad, i.e. straight ahead)
ros2 topic pub -r 10 /scan sensor_msgs/msg/LaserScan \
"{angle_min: -1.57, angle_max: 1.57, angle_increment: 0.1013, range_min: 0.05, range_max: 10.0, ranges: [3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 0.3, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0]}"

# terminal 3 - ask for 0.5 m/s forward; /cmd_vel should show linear.x == 0.0
# and /obstacle_detected should be true
ros2 topic pub -r 5 /cmd_vel_in geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
ros2 topic echo /cmd_vel
ros2 topic echo /obstacle_detected

# make the obstacle far away (edit the array) or raise the distances:
ros2 param set /obstacle_stop stop_distance 0.2
```

With a return at 0.7 m instead of 0.3 m you should see `linear.x` come out at
half the requested value (0.25 for a 0.5 request), which is the slow-down zone
in action. `test_filter_logic.py` covers those cases numerically.
