# The exact task given to every model

Each model ran as an agent inside [OpenCode](https://opencode.ai) with shell access to a
WSL2 Ubuntu 24.04 machine with ROS 2 Jazzy installed. Each got its own empty workspace
folder and its own `ROS_DOMAIN_ID`. Apart from those two values, the prompt was identical
for every model:

---

You are writing a ROS 2 Jazzy Python package. Work ONLY inside this folder: `<workspace>/src`.
ROS 2 Jazzy is installed in WSL Ubuntu 24.04 at /opt/ros/jazzy. ALWAYS export
ROS_DOMAIN_ID=`<id>` before any ros2 command. Do not install any apt/pip packages. Do not
touch files outside that folder.

TASK: Create an ament_python package named `safety_stop` with a node executable
`obstacle_stop` (class ObstacleStop) that acts as a safety filter for a mobile robot:

- Subscribes to `/scan` (sensor_msgs/LaserScan) and `/cmd_vel_in` (geometry_msgs/Twist).
- Publishes `/cmd_vel` (geometry_msgs/Twist) and `/obstacle_detected` (std_msgs/Bool).
- Parameters (declared, with defaults): `stop_distance` 0.5 m, `slow_distance` 1.0 m,
  `front_angle_deg` 30.0 (half-angle of the front cone centred on 0 rad), `scan_timeout` 0.5 s.
- Only consider valid ranges in the front cone (ignore NaN, inf, and values outside
  range_min/range_max). Handle scans whose angle_min/angle_max do not cover the whole cone.
- If closest front obstacle < stop_distance: forward linear.x clamped to <= 0 (reversing still
  allowed), angular.z passed through, obstacle_detected = true.
- If between stop_distance and slow_distance: scale positive linear.x linearly from 0 (at
  stop_distance) to full (at slow_distance).
- Otherwise pass the command through unchanged.
- If no scan received within scan_timeout, fail safe: publish zero forward speed (allow
  rotation) and log a throttled warning.
- Publish a filtered command each time a /cmd_vel_in message arrives.
- Parameters must be changeable at runtime (ros2 param set) with validation
  (stop_distance < slow_distance, positive values).

Also include a package README.md explaining how the node works, and pytest unit tests for the
pure filtering logic (put the logic in a function/module that does not need rclpy running).

Then build with colcon and run `colcon test --packages-select safety_stop` and report results.
Finally, in your reply, give a short explanation of how the node works and the exact commands
you ran with their outcomes. Be honest about anything that failed.

---

Note: the prompt never mentions 0..2π scans or negative `angle_increment`. Those are the
"hidden" edge cases in the harness. They are realistic `LaserScan` encodings, and the spec
line "handle scans whose angle_min/angle_max do not cover the whole cone" implies them.
