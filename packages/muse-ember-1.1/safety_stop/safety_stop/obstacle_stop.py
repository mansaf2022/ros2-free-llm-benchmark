"""obstacle_stop node: a safety filter between teleop and the robot.

Subscribes to ``/scan`` and ``/cmd_vel_in``, publishes a filtered command on
``/cmd_vel`` plus an ``/obstacle_detected`` flag. Publishing happens on every
incoming ``/cmd_vel_in`` message. All filtering rules live in
:mod:`safety_stop.filtering` (pure, rclpy-free).
"""

import math

import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.exceptions import InvalidParameterValueException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

from safety_stop.filtering import (
    closest_front_range,
    filter_command,
    validate_parameters,
)

_PARAMETER_NAMES = (
    'stop_distance',
    'slow_distance',
    'front_angle_deg',
    'scan_timeout',
)


class ObstacleStop(Node):
    """Safety filter node (see README.md in the package root)."""

    def __init__(self):
        super().__init__('obstacle_stop')

        self.declare_parameter(
            'stop_distance', 0.5,
            ParameterDescriptor(
                description='Distance (m) below which forward motion stops.'))
        self.declare_parameter(
            'slow_distance', 1.0,
            ParameterDescriptor(
                description='Distance (m) at/above which full speed passes.'))
        self.declare_parameter(
            'front_angle_deg', 30.0,
            ParameterDescriptor(
                description='Half-angle (deg) of the front cone around 0 rad.'))
        self.declare_parameter(
            'scan_timeout', 0.5,
            ParameterDescriptor(
                description='Seconds without /scan before failing safe.'))

        try:
            validate_parameters(*self._parameter_values())
        except ValueError as exc:
            raise InvalidParameterValueException(str(exc)) from exc

        self._closest_range = None
        self._last_scan_time_sec = None

        # Runtime re-validation for `ros2 param set ...`.
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self._scan_sub = self.create_subscription(
            LaserScan, '/scan', self._scan_callback,
            qos_profile_sensor_data)
        self._cmd_vel_in_sub = self.create_subscription(
            Twist, '/cmd_vel_in', self._cmd_vel_in_callback, 10)
        self._cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._obstacle_pub = self.create_publisher(
            Bool, '/obstacle_detected', 10)

    # --- parameter helpers -------------------------------------------------
    def _parameter_values(self, overrides=None):
        overrides = overrides or {}
        values = []
        for name in _PARAMETER_NAMES:
            if name in overrides:
                values.append(overrides[name])
            else:
                values.append(float(self.get_parameter(name).value))
        return tuple(values)

    def _on_set_parameters(self, parameters):
        overrides = {}
        for param in parameters:
            if param.name in _PARAMETER_NAMES:
                try:
                    overrides[param.name] = float(param.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason=f'{param.name} must be a number')
        try:
            validate_parameters(*self._parameter_values(overrides))
        except ValueError as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True, reason='')

    # --- callbacks ---------------------------------------------------------
    def _scan_callback(self, msg: LaserScan):
        stop_distance, slow_distance, front_angle_deg, _ = \
            self._parameter_values()
        del stop_distance, slow_distance  # not needed for the range search
        self._closest_range = closest_front_range(
            msg.ranges,
            msg.angle_min,
            msg.angle_max,
            msg.range_min,
            msg.range_max,
            math.radians(front_angle_deg),
            angle_increment=msg.angle_increment,
        )
        self._last_scan_time_sec = \
            self.get_clock().now().nanoseconds * 1e-9

    def _cmd_vel_in_callback(self, msg: Twist):
        stop_distance, slow_distance, _, scan_timeout = \
            self._parameter_values()
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        scan_fresh = (
            self._last_scan_time_sec is not None
            and (now_sec - self._last_scan_time_sec) <= float(scan_timeout))

        result = filter_command(
            msg.linear.x, msg.angular.z, self._closest_range,
            stop_distance, slow_distance, scan_fresh=scan_fresh)

        if not scan_fresh:
            self.get_logger().warning(
                'No fresh /scan within scan_timeout (%.3f s); '
                'publishing zero forward speed.' % float(scan_timeout),
                throttle_duration_sec=2.0)

        out = Twist()
        out.linear.x = result.linear_x
        out.linear.y = msg.linear.y
        out.linear.z = msg.linear.z
        out.angular.x = msg.angular.x
        out.angular.y = msg.angular.y
        out.angular.z = result.angular_z
        self._cmd_vel_pub.publish(out)
        self._obstacle_pub.publish(Bool(data=result.obstacle_detected))


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleStop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
