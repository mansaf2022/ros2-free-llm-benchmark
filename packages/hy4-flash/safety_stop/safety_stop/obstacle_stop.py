"""ROS 2 node implementing a front-obstacle safety filter for a robot."""

import time

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from safety_stop.filter_logic import (
    closest_front_distance,
    filter_command,
    is_scan_stale,
    validate_parameters,
)


class ObstacleStop(Node):
    """Stop/slow a robot when a lidar reports an obstacle in front."""

    def __init__(self):
        super().__init__('obstacle_stop')

        self.declare_parameter('stop_distance', 0.5)
        self.declare_parameter('slow_distance', 1.0)
        self.declare_parameter('front_angle_deg', 30.0)
        self.declare_parameter('scan_timeout', 0.5)

        self.add_on_set_parameters_callback(self._on_parameter_change)

        self._last_scan = None
        self._last_scan_time = None

        self._scan_sub = self.create_subscription(
            LaserScan, '/scan', self._on_scan, 10)
        self._cmd_sub = self.create_subscription(
            Twist, '/cmd_vel_in', self._on_cmd, 10)
        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._obstacle_pub = self.create_publisher(Bool, '/obstacle_detected', 10)

        self.get_logger().info('obstacle_stop started')

    def _on_parameter_change(self, params):
        """Reject parameter updates that would break the filter invariants."""
        candidates = {
            name: self.get_parameter(name).value
            for name in ('stop_distance', 'slow_distance',
                         'front_angle_deg', 'scan_timeout')
        }
        for param in params:
            if param.name in candidates:
                candidates[param.name] = param.value

        result = SetParametersResult(successful=True)
        try:
            validate_parameters(**candidates)
        except (ValueError, TypeError) as exc:
            result.successful = False
            result.reason = str(exc)
        return result

    def _on_scan(self, msg):
        self._last_scan = msg
        self._last_scan_time = time.monotonic()

    def _on_cmd(self, msg):
        now = time.monotonic()
        timeout = self.get_parameter('scan_timeout').value

        out = Twist()
        out.linear.x = msg.linear.x
        out.linear.y = msg.linear.y
        out.linear.z = msg.linear.z
        out.angular.x = msg.angular.x
        out.angular.y = msg.angular.y
        out.angular.z = msg.angular.z

        obstacle = False

        if is_scan_stale(self._last_scan_time, now, timeout):
            self.get_logger().warn(
                'No /scan received within scan_timeout seconds; '
                'fail-safe: zeroing forward speed.',
                throttle_duration_sec=1.0)
            out.linear.x = 0.0
        else:
            closest = closest_front_distance(
                self._last_scan,
                self.get_parameter('front_angle_deg').value)
            x, angular_z, obstacle = filter_command(
                msg.linear.x,
                msg.angular.z,
                closest,
                self.get_parameter('stop_distance').value,
                self.get_parameter('slow_distance').value)
            out.linear.x = x
            out.angular.z = angular_z

        self._cmd_pub.publish(out)

        flag = Bool()
        flag.data = bool(obstacle)
        self._obstacle_pub.publish(flag)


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
