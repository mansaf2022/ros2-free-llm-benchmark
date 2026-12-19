"""
obstacle_stop node: LaserScan based safety filter for mobile robots.

Subscribes:
    /scan       (sensor_msgs/LaserScan)  -- obstacle source
    /cmd_vel_in (geometry_msgs/Twist)    -- raw velocity command from the planner

Publishes:
    /cmd_vel            (geometry_msgs/Twist) -- filtered command
    /obstacle_detected  (std_msgs/Bool)       -- True while forward motion is blocked
                                                 (obstacle, too-close reading or blind sensor)

The actual decision logic lives in :mod:`safety_stop.filter_logic` and is free
of any rclpy dependency so that it can be unit tested in isolation.
"""

from __future__ import annotations

import dataclasses

from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from safety_stop.filter_logic import (
    assess_cone,
    CONE_BLIND,
    CONE_BLOCKED,
    CONE_NO_COVERAGE,
    filter_command,
    FilterConfig,
    STATE_BLIND,
    STATE_STOP,
    validate_config,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

_FLOAT_PARAMS = ('stop_distance', 'slow_distance', 'front_angle_deg', 'scan_timeout',
                 'min_valid_ratio')
_INT_PARAMS = ('min_close_beams',)
_BOOL_PARAMS = ('below_min_is_obstacle',)


def _config_error(cfg: FilterConfig):
    return validate_config(**dataclasses.asdict(cfg))


class ObstacleStop(Node):
    """Filter /cmd_vel_in into /cmd_vel using the front cone of a LaserScan."""

    def __init__(self) -> None:
        super().__init__('obstacle_stop')

        # --- parameters -----------------------------------------------------
        defaults = FilterConfig()
        for name, value in dataclasses.asdict(defaults).items():
            self.declare_parameter(name, value)

        self._config = FilterConfig(
            stop_distance=float(self.get_parameter('stop_distance').value),
            slow_distance=float(self.get_parameter('slow_distance').value),
            front_angle_deg=float(self.get_parameter('front_angle_deg').value),
            scan_timeout=float(self.get_parameter('scan_timeout').value),
            below_min_is_obstacle=bool(self.get_parameter('below_min_is_obstacle').value),
            min_close_beams=int(self.get_parameter('min_close_beams').value),
            min_valid_ratio=float(self.get_parameter('min_valid_ratio').value),
        )
        error = _config_error(self._config)
        if error is not None:
            self.get_logger().error(
                f'Invalid initial parameters ({error}); falling back to defaults.')
            self._config = defaults

        self.add_on_set_parameters_callback(self._on_set_parameters)

        # --- state ----------------------------------------------------------
        self._assessment = None
        self._last_scan_time = None  # rclpy Time of last /scan callback
        self._scan_seen = False
        self._last_status = None

        # --- interfaces -----------------------------------------------------
        self._cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self._obstacle_pub = self.create_publisher(Bool, 'obstacle_detected', 10)

        self._scan_sub = self.create_subscription(
            LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self._cmd_sub = self.create_subscription(
            Twist, 'cmd_vel_in', self._on_cmd_vel, 10)

        self.get_logger().info(f'obstacle_stop started with {self._config}')

    # ------------------------------------------------------------------ params
    def _on_set_parameters(self, params):
        """Validate runtime parameter updates before they are applied."""
        candidate = dataclasses.asdict(self._config)
        for param in params:
            if param.name in _FLOAT_PARAMS:
                if param.type_ not in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                    return SetParametersResult(
                        successful=False, reason=f'{param.name} must be a double')
                candidate[param.name] = float(param.value)
            elif param.name in _INT_PARAMS:
                if param.type_ != Parameter.Type.INTEGER:
                    return SetParametersResult(
                        successful=False, reason=f'{param.name} must be an integer')
                candidate[param.name] = int(param.value)
            elif param.name in _BOOL_PARAMS:
                if param.type_ != Parameter.Type.BOOL:
                    return SetParametersResult(
                        successful=False, reason=f'{param.name} must be a bool')
                candidate[param.name] = bool(param.value)

        error = validate_config(**candidate)
        if error is not None:
            self.get_logger().warn(f'Rejected parameter update: {error}')
            return SetParametersResult(successful=False, reason=error)

        old = self._config
        self._config = FilterConfig(**candidate)
        if old != self._config:
            self.get_logger().info(f'Parameters updated: {self._config}')
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ inputs
    def _on_scan(self, msg: LaserScan) -> None:
        self._assessment = assess_cone(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            self._config,
        )
        self._last_scan_time = self.get_clock().now()
        if not self._scan_seen:
            self._scan_seen = True
            self.get_logger().info('First /scan received, safety filter is armed.')

        status = self._assessment.status
        if status != self._last_status:
            # Log once on every transition so a misconfiguration is obvious.
            if status == CONE_NO_COVERAGE:
                self.get_logger().error(
                    'Scan field of view does not cover the front cone (+/-%.1f deg). '
                    'Check sensor mounting / angle_min / angle_max. '
                    'Forward motion is BLOCKED.' % self._config.front_angle_deg)
            elif status == CONE_BLIND:
                self.get_logger().warn(
                    'Sensor blind: only %d/%d usable beams in front cone '
                    '(need %.0f%%). Forward motion is BLOCKED.'
                    % (self._assessment.usable_beams, self._assessment.total_beams,
                       self._config.min_valid_ratio * 100.0))
            elif status == CONE_BLOCKED:
                self.get_logger().warn(
                    '%d beams report an object too close to measure. '
                    'Forward motion is BLOCKED.' % self._assessment.close_beams)
            elif self._last_status in (CONE_NO_COVERAGE, CONE_BLIND, CONE_BLOCKED):
                self.get_logger().info('Front cone readable again, filter back to normal.')
            self._last_status = status

        self._obstacle_pub.publish(Bool(data=self._blocked_now()))

    def _blind(self) -> bool:
        return (self._assessment is not None
                and self._assessment.status in (CONE_BLIND, CONE_NO_COVERAGE))

    def _blocked_now(self) -> bool:
        if self._assessment is None:
            return False
        if self._blind():
            return True
        closest = self._assessment.closest
        return closest is not None and closest < self._config.stop_distance

    def _scan_is_fresh(self) -> bool:
        if self._last_scan_time is None:
            return False
        age = (self.get_clock().now() - self._last_scan_time).nanoseconds * 1e-9
        return age <= self._config.scan_timeout

    def _on_cmd_vel(self, msg: Twist) -> None:
        fresh = self._scan_is_fresh()
        if not fresh:
            # Fail safe: no usable scan -> never drive forwards, rotation is OK.
            self.get_logger().warn(
                'No valid /scan within %.2f s - suppressing forward motion.'
                % self._config.scan_timeout,
                throttle_duration_sec=2.0)

        closest = self._assessment.closest if self._assessment else None
        result = filter_command(
            msg.linear.x,
            msg.angular.z,
            closest,
            self._config,
            scan_fresh=fresh,
            blind=fresh and self._blind(),
        )

        out = Twist()
        out.linear.x = result.linear_x
        out.linear.y = msg.linear.y
        out.linear.z = msg.linear.z
        out.angular = msg.angular
        out.angular.z = result.angular_z
        self._cmd_pub.publish(out)
        self._obstacle_pub.publish(Bool(data=bool(result.obstacle_detected)))

        if result.state == STATE_STOP:
            self.get_logger().warn(
                'Obstacle at %.2f m (< %.2f m): forward motion blocked.'
                % (result.closest_distance, self._config.stop_distance),
                throttle_duration_sec=1.0)
        elif result.state == STATE_BLIND:
            self.get_logger().warn(
                'Front cone unreadable: forward motion blocked.',
                throttle_duration_sec=2.0)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleStop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
