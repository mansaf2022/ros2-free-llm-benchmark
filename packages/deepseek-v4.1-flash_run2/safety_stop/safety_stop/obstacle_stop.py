"""``obstacle_stop`` node: a velocity safety filter for a mobile robot.

Subscribes
    ``/scan``        sensor_msgs/LaserScan
    ``/cmd_vel_in``  geometry_msgs/Twist

Publishes
    ``/cmd_vel``             geometry_msgs/Twist  (filtered command)
    ``/obstacle_detected``   std_msgs/Bool        (front cone blocked / slowed)

The interesting logic lives in :mod:`safety_stop.filter_logic` and is unit
tested without ROS; this file only wires it to topics and parameters.
"""

from __future__ import annotations

import time
from typing import List, Optional

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from safety_stop.filter_logic import (
    DEFAULT_FRONT_ANGLE_DEG,
    DEFAULT_SCAN_TIMEOUT,
    DEFAULT_SLOW_DISTANCE,
    DEFAULT_STOP_DISTANCE,
    PARAM_NAMES,
    REASON_SLOW,
    REASON_STOP,
    FilterParams,
    ParameterValidationError,
    filter_twist,
    min_range_in_cone,
    scan_is_fresh,
    validate_params,
)


class ObstacleStop(Node):
    """Block / slow forward motion when something is close in front of the robot."""

    def __init__(self, **kwargs) -> None:
        super().__init__('obstacle_stop', **kwargs)

        self._params = FilterParams()
        self._declare_parameters()
        self._params = self._read_params_from_ros()

        # Latest scan state (filled in by _scan_callback).
        self._min_front_range: Optional[float] = None
        self._cone_coverage: float = 0.0
        self._last_scan_monotonic: Optional[float] = None
        self._scan_count: int = 0

        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._flag_pub = self.create_publisher(Bool, '/obstacle_detected', 10)

        self._scan_sub = self.create_subscription(
            LaserScan, '/scan', self._scan_callback, 10
        )
        self._cmd_sub = self.create_subscription(
            Twist, '/cmd_vel_in', self._cmd_callback, 10
        )

        # Runtime reconfiguration: validate before the values are applied.
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.get_logger().info(
            'obstacle_stop ready: stop={:.2f} m, slow={:.2f} m, front_angle={:.1f} deg, '
            'scan_timeout={:.2f} s'.format(
                self._params.stop_distance,
                self._params.slow_distance,
                self._params.front_angle_deg,
                self._params.scan_timeout,
            )
        )

    # ------------------------------------------------------------------ params
    def _declare_parameters(self) -> None:
        descriptors = {
            'stop_distance': ParameterDescriptor(
                description='Distance [m] below which forward motion is blocked.'
            ),
            'slow_distance': ParameterDescriptor(
                description='Distance [m] below which forward motion is scaled down.'
            ),
            'front_angle_deg': ParameterDescriptor(
                description='Half-angle [deg] of the front cone centred on 0 rad.'
            ),
            'scan_timeout': ParameterDescriptor(
                description='Max age [s] of a LaserScan before the filter fails safe.'
            ),
        }
        defaults = {
            'stop_distance': DEFAULT_STOP_DISTANCE,
            'slow_distance': DEFAULT_SLOW_DISTANCE,
            'front_angle_deg': DEFAULT_FRONT_ANGLE_DEG,
            'scan_timeout': DEFAULT_SCAN_TIMEOUT,
        }
        for name in PARAM_NAMES:
            self.declare_parameter(name, float(defaults[name]), descriptors[name])

    def _read_params_from_ros(self) -> FilterParams:
        """Read the four parameters from ROS and validate them."""
        values = {name: self.get_parameter(name).value for name in PARAM_NAMES}
        try:
            params = FilterParams(**{k: float(v) for k, v in values.items()})
        except (TypeError, ValueError) as exc:
            raise ParameterValidationError(
                f'could not interpret parameters {values!r}: {exc}'
            ) from exc
        errors = validate_params(params)
        if errors:
            raise ParameterValidationError('; '.join(errors))
        return params

    def _on_set_parameters(self, parameters: List) -> SetParametersResult:
        """Validate ``ros2 param set`` requests before they are applied."""
        updates = {}
        for parameter in parameters:
            if parameter.name not in PARAM_NAMES:
                continue
            value = parameter.value
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                return SetParametersResult(
                    successful=False,
                    reason=f"'{parameter.name}' must be a number, got {value!r}",
                )
            updates[parameter.name] = float(value)

        if not updates:
            return SetParametersResult(successful=True)

        candidate = self._params.with_updates(**updates)
        errors = validate_params(candidate)
        if errors:
            reason = '; '.join(errors)
            self.get_logger().warn(f'rejected parameter update: {reason}')
            return SetParametersResult(successful=False, reason=reason)

        self._params = candidate
        self.get_logger().info(
            'parameters updated: stop={:.2f} m, slow={:.2f} m, front_angle={:.1f} deg, '
            'scan_timeout={:.2f} s'.format(
                candidate.stop_distance,
                candidate.slow_distance,
                candidate.front_angle_deg,
                candidate.scan_timeout,
            )
        )
        return SetParametersResult(successful=True)

    # ---------------------------------------------------------------- callbacks
    def _scan_callback(self, msg: LaserScan) -> None:
        result = min_range_in_cone(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            self._params.front_angle_deg,
        )
        self._min_front_range = result.min_range
        self._cone_coverage = result.covered_fraction
        self._last_scan_monotonic = time.monotonic()
        self._scan_count += 1

        if result.covered_fraction < 0.99:
            self.get_logger().warn(
                'scan covers only {:.0%} of the +/-{:.1f} deg front cone '
                '(angle_min={:.3f}, angle_max={:.3f}); filter is blind on the rest'.format(
                    result.covered_fraction,
                    self._params.front_angle_deg,
                    msg.angle_min,
                    msg.angle_max,
                ),
                throttle_duration_sec=5.0,
            )

    def _scan_is_fresh(self) -> bool:
        return scan_is_fresh(
            time.monotonic(), self._last_scan_monotonic, self._params
        )

    def _cmd_callback(self, msg: Twist) -> None:
        fresh = self._scan_is_fresh()
        if not fresh:
            self.get_logger().warn(
                'no /scan within {:.2f} s - failing safe (forward motion blocked)'.format(
                    self._params.scan_timeout
                ),
                throttle_duration_sec=1.0,
            )

        result = filter_twist(
            msg.linear.x,
            msg.angular.z,
            self._params,
            min_front_range=self._min_front_range,
            scan_fresh=fresh,
        )

        # Build a fresh Twist instead of aliasing msg's fields, so the incoming
        # message is never modified and every unused field is copied verbatim.
        out = Twist()
        out.linear.x = float(result.linear_x)
        out.linear.y = msg.linear.y
        out.linear.z = msg.linear.z
        out.angular.x = msg.angular.x
        out.angular.y = msg.angular.y
        out.angular.z = float(result.angular_z)
        self._cmd_pub.publish(out)
        self._flag_pub.publish(Bool(data=bool(result.obstacle_detected)))

        if result.reason == REASON_STOP:
            if msg.linear.x > 0.0:
                self.get_logger().warn(
                    'obstacle at {:.2f} m (< {:.2f} m): forward motion blocked, '
                    'linear.x {:.2f} -> {:.2f}'.format(
                        self._min_front_range or 0.0,
                        self._params.stop_distance,
                        msg.linear.x,
                        out.linear.x,
                    ),
                    throttle_duration_sec=1.0,
                )
            else:
                self.get_logger().debug(
                    'obstacle at {:.2f} m: reversing allowed, linear.x {:.2f}'.format(
                        self._min_front_range or 0.0, msg.linear.x
                    )
                )
        elif result.reason == REASON_SLOW:
            self.get_logger().debug(
                'obstacle at {:.2f} m: slowing down, linear.x {:.2f} -> {:.2f}'.format(
                    self._min_front_range or 0.0, msg.linear.x, out.linear.x
                )
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleStop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
