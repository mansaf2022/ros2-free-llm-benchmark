# safety_stop

A ROS 2 Jazzy safety-filter node for a mobile robot. It sits between a
velocity commander and the robot base: it listens to the desired command,
checks a 2D lidar for obstacles in front, and publishes a filtered command.

## Node: `obstacle_stop`

### Topics

| Topic | Direction | Type | Purpose |
| --- | --- | --- | --- |
| `/scan` | subscribe | `sensor_msgs/LaserScan` | Lidar ranges |
| `/cmd_vel_in` | subscribe | `geometry_msgs/Twist` | Desired velocity |
| `/cmd_vel` | publish | `geometry_msgs/Twist` | Filtered velocity |
| `/obstacle_detected` | publish | `std_msgs/Bool` | True when an obstacle is inside `stop_distance` |

A filtered command (and the obstacle flag) is published **every time** a
`/cmd_vel_in` message arrives.

### Parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `stop_distance` | `0.5` m | Below this distance, forward motion is stopped |
| `slow_distance` | `1.0` m | Above this distance, full commanded speed is allowed |
| `front_angle_deg` | `30.0` deg | Half-angle of the front cone centred on 0 rad (so +/-30 deg by default) |
| `scan_timeout` | `0.5` s | Max age of the latest scan before failing safe |

All parameters can be changed at runtime with `ros2 param set`. Updates are
validated: all values must be positive and `stop_distance` must be strictly
less than `slow_distance`; invalid updates are rejected.

## How it works

For each incoming command, the node looks at each laser beam whose angle
falls inside the front cone. Only valid readings are considered: NaN,
infinity, and values outside `range_min`/`range_max` are ignored. Each beam's
own angle is used, so scans that cover only part of the cone are handled
correctly. The smallest valid range is the "closest front obstacle".

* **Closer than `stop_distance`:** forward `linear.x` is clamped to `<= 0`
  (so reversing is still allowed), `angular.z` is passed through unchanged,
  and `/obstacle_detected` is `true`.
* **Between `stop_distance` and `slow_distance`:** positive `linear.x` is
  scaled linearly from 0 (at `stop_distance`) to the full command (at
  `slow_distance`). Reversing is unaffected and `angular.z` passes through.
* **Farther than `slow_distance` (or no valid front reading):** the command
  passes through unchanged.

If no scan has been received within `scan_timeout`, the node fails safe: it
publishes `linear.x = 0` (rotation is still allowed) and emits a throttled
warning.

## Build and run

```bash
export ROS_DOMAIN_ID=12
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 run safety_stop obstacle_stop
```

Example runtime changes:

```bash
ros2 param set /obstacle_stop stop_distance 0.7
ros2 param set /obstacle_stop slow_distance 1.5
```

## Tests

The decision logic lives in `safety_stop/filter_logic.py`, which has no ROS
dependency, so it is unit-tested with pytest:

```bash
export ROS_DOMAIN_ID=12
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon test --packages-select safety_stop
colcon test-result --verbose
```
