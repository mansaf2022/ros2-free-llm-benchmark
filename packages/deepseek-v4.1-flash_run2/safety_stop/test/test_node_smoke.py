"""Node-level tests: wiring, callbacks and runtime parameter validation.

These need ``rclpy`` but no external processes or graph traffic: publishers are
replaced by simple recording stubs and the callbacks are called directly.
Skipped when ROS 2 / rclpy is not available (plain pytest outside ROS).
"""

import math

import pytest

rclpy = pytest.importorskip('rclpy', reason='ROS 2 not available')

from geometry_msgs.msg import Twist  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402

from safety_stop import obstacle_stop as node_module  # noqa: E402


class RecordingPublisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


@pytest.fixture()
def ros_node():
    rclpy.init()
    node = node_module.ObstacleStop()
    try:
        yield node
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def make_scan(front_range, n=61, angle_min_deg=-30.0, inc_deg=1.0):
    """Scan covering -30..+30 deg at 1 deg steps with one ray at ``front_range``."""
    scan = LaserScan()
    scan.angle_min = math.radians(angle_min_deg)
    scan.angle_max = math.radians(angle_min_deg + (n - 1) * inc_deg)
    scan.angle_increment = math.radians(inc_deg)
    scan.range_min = 0.05
    scan.range_max = 10.0
    scan.ranges = [3.0] * n
    scan.ranges[n // 2] = front_range
    return scan


def test_node_class_exists():
    assert hasattr(node_module, 'ObstacleStop')
    assert hasattr(node_module, 'main')


def test_default_parameters(ros_node):
    assert ros_node.get_parameter('stop_distance').value == pytest.approx(0.5)
    assert ros_node.get_parameter('slow_distance').value == pytest.approx(1.0)
    assert ros_node.get_parameter('front_angle_deg').value == pytest.approx(30.0)
    assert ros_node.get_parameter('scan_timeout').value == pytest.approx(0.5)
    assert ros_node._params.stop_distance == pytest.approx(0.5)


def _run_command(node, scan, linear_x, angular_z=0.0):
    cmd_pub = RecordingPublisher()
    flag_pub = RecordingPublisher()
    node._cmd_pub = cmd_pub
    node._flag_pub = flag_pub
    if scan is not None:
        node._scan_callback(scan)
    twist = Twist()
    twist.linear.x = linear_x
    twist.angular.z = angular_z
    node._cmd_callback(twist)
    return cmd_pub.messages[-1], flag_pub.messages[-1].data


def test_callbacks_stop_zone(ros_node):
    out, flag = _run_command(ros_node, make_scan(0.3), 0.5, 0.2)
    assert out.linear.x == pytest.approx(0.0)
    assert out.angular.z == pytest.approx(0.2)
    assert flag is True


def test_callbacks_slow_zone(ros_node):
    out, flag = _run_command(ros_node, make_scan(0.75), 0.5, 0.1)
    assert out.linear.x == pytest.approx(0.25)
    assert out.angular.z == pytest.approx(0.1)
    assert flag is True


def test_callbacks_clear(ros_node):
    out, flag = _run_command(ros_node, make_scan(3.0), 0.5, 0.1)
    assert out.linear.x == pytest.approx(0.5)
    assert out.angular.z == pytest.approx(0.1)
    assert flag is False


def test_callbacks_stale_scan_fails_safe(ros_node):
    out, flag = _run_command(ros_node, None, 0.5, 0.1)
    assert out.linear.x == pytest.approx(0.0)
    assert out.angular.z == pytest.approx(0.1)
    assert flag is True


def test_incoming_message_is_not_mutated(ros_node):
    ros_node._cmd_pub = RecordingPublisher()
    ros_node._flag_pub = RecordingPublisher()
    ros_node._scan_callback(make_scan(0.2))
    twist = Twist()
    twist.linear.x = 0.5
    twist.angular.z = 0.1
    ros_node._cmd_callback(twist)
    assert twist.linear.x == pytest.approx(0.5)
    assert twist.angular.z == pytest.approx(0.1)


def test_runtime_param_change_is_applied(ros_node):
    results = ros_node.set_parameters(
        [Parameter('stop_distance', Parameter.Type.DOUBLE, 0.2),
         Parameter('slow_distance', Parameter.Type.DOUBLE, 0.4)]
    )
    assert all(r.successful for r in results)
    assert ros_node._params.stop_distance == pytest.approx(0.2)
    out, _ = _run_command(ros_node, make_scan(0.3), 1.0)
    assert out.linear.x == pytest.approx(0.5)


def test_runtime_param_change_rejects_inconsistent_values(ros_node):
    results = ros_node.set_parameters(
        [Parameter('stop_distance', Parameter.Type.DOUBLE, 2.0)]
    )
    assert results[0].successful is False
    assert 'stop_distance' in results[0].reason
    # Old value is kept.
    assert ros_node.get_parameter('stop_distance').value == pytest.approx(0.5)
    assert ros_node._params.stop_distance == pytest.approx(0.5)


def test_runtime_param_change_rejects_non_positive_and_negative_timeout(ros_node):
    for name in ('stop_distance', 'slow_distance', 'front_angle_deg', 'scan_timeout'):
        result = ros_node.set_parameters(
            [Parameter(name, Parameter.Type.DOUBLE, -1.0)]
        )[0]
        assert result.successful is False, name
    assert ros_node._params.scan_timeout == pytest.approx(0.5)


def test_runtime_param_change_rejects_bool(ros_node):
    result = ros_node.set_parameters(
        [Parameter('stop_distance', Parameter.Type.BOOL, True)]
    )[0]
    assert result.successful is False
