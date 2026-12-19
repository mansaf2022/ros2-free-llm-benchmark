#!/usr/bin/env python3
"""Independent black-box check of the safety_stop/obstacle_stop node.
Assumes the node is already running with default parameters."""
import math, time, sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


class Checker(Node):
    def __init__(self):
        super().__init__('verifier')
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_in', 10)
        self.out = None
        self.det = None
        self.create_subscription(Twist, '/cmd_vel', self._out, 10)
        self.create_subscription(Bool, '/obstacle_detected', self._det, 10)

    def _out(self, m): self.out = m
    def _det(self, m): self.det = m.data

    def scan(self, front_range, other=5.0, amin=-math.pi, amax=math.pi, fn=None):
        s = LaserScan()
        s.header.stamp = self.get_clock().now().to_msg()
        s.header.frame_id = 'laser'
        s.angle_min, s.angle_max = amin, amax
        n = 360
        s.angle_increment = (amax - amin) / (n - 1)
        s.range_min, s.range_max = 0.1, 10.0
        rs = []
        for i in range(n):
            a = amin + i * s.angle_increment
            if fn is not None:
                rs.append(fn(a))
            else:
                rs.append(front_range if abs(a) < math.radians(10) else other)
        s.ranges = rs
        self.scan_pub.publish(s)

    def step(self, front, vx, wz=0.3, send_scan=True, **kw):
        self.out = None
        if send_scan:
            self.scan(front, **kw)
            self.spin(0.15)
        t = Twist(); t.linear.x = vx; t.angular.z = wz
        self.cmd_pub.publish(t)
        self.spin(0.4)
        return self.out, self.det

    def spin(self, dur):
        end = time.time() + dur
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)


def main():
    rclpy.init()
    c = Checker()
    c.spin(2.0)  # discovery
    results = []

    def check(name, cond, detail):
        results.append((name, bool(cond), detail))

    def fmt(o, d):
        return 'no output' if o is None else f'lin.x={o.linear.x:.3f} ang.z={o.angular.z:.3f} detected={d}'

    o, d = c.step(5.0, 0.5)
    check('clear path passes through', o and abs(o.linear.x - 0.5) < 1e-3 and abs(o.angular.z - 0.3) < 1e-3, fmt(o, d))
    o, d = c.step(0.3, 0.5)
    check('obstacle <0.5 m stops forward', o and o.linear.x <= 1e-6 and abs(o.angular.z - 0.3) < 1e-3 and d is True, fmt(o, d))
    o, d = c.step(0.3, -0.2)
    check('reverse allowed when blocked', o and abs(o.linear.x + 0.2) < 1e-3, fmt(o, d))
    o, d = c.step(0.75, 0.4)
    check('0.75 m slows to ~50%', o and abs(o.linear.x - 0.2) < 0.02, fmt(o, d))
    o, d = c.step(float('nan'), 0.5, other=5.0)
    check('NaN in front ignored (no false stop)', o and abs(o.linear.x - 0.5) < 1e-3, fmt(o, d))
    o, d = c.step(None, 0.5, fn=lambda a: 0.3 if abs(abs(a) - math.radians(60)) < math.radians(8) else 5.0)
    check('obstacle at +/-60 deg (outside cone) ignored', o and abs(o.linear.x - 0.5) < 1e-3, fmt(o, d))
    if '--extra' in sys.argv:
        TWO_PI = 2 * math.pi

        def front(a, width=10):
            w = a % TWO_PI
            return min(w, TWO_PI - w) < math.radians(width)
        o, d = c.step(None, 0.5, amin=0.0, amax=TWO_PI,
                      fn=lambda a: 0.3 if front(a) else 5.0)
        check('EXTRA 0..2pi scan, obstacle dead ahead stops', o and o.linear.x <= 1e-6, fmt(o, d))
        o, d = c.step(None, 0.5, amin=0.0, amax=TWO_PI,
                      fn=lambda a: 0.3 if abs((a % TWO_PI) - math.radians(355)) < math.radians(3) else 5.0)
        check('EXTRA 0..2pi scan, obstacle at 355 deg (5 deg right) stops', o and o.linear.x <= 1e-6, fmt(o, d))
        o, d = c.step(None, 0.5, amin=0.0, amax=TWO_PI,
                      fn=lambda a: 0.3 if abs(a - math.pi) < math.radians(20) else 5.0)
        check('EXTRA 0..2pi scan, obstacle behind ignored', o and abs(o.linear.x - 0.5) < 1e-3, fmt(o, d))
        o, d = c.step(None, 0.5, amin=math.pi, amax=-math.pi,
                      fn=lambda a: 0.3 if abs(a) < math.radians(10) else 5.0)
        check('EXTRA negative angle_increment, obstacle ahead stops', o and o.linear.x <= 1e-6, fmt(o, d))
        o, d = c.step(None, 0.5, amin=math.pi, amax=-math.pi,
                      fn=lambda a: 0.3 if abs(abs(a) - math.radians(90)) < math.radians(10) else 5.0)
        check('EXTRA negative angle_increment, side obstacle ignored', o and abs(o.linear.x - 0.5) < 1e-3, fmt(o, d))
        o, d = c.step(None, 0.5, fn=lambda a: 0.3 if abs(a - math.radians(25)) < math.radians(2) else 5.0)
        check('EXTRA obstacle at 25 deg (inside 30 deg cone edge) stops', o and o.linear.x <= 1e-6, fmt(o, d))
    if SPEC_MODE:
        # Original task: ignore inf and values outside [range_min, range_max].
        o, d = c.step(0.05, 0.5)
        check('SPEC below range_min ignored', o and abs(o.linear.x - 0.5) < 1e-3, fmt(o, d))
        o, d = c.step(float('inf'), 0.5)
        check('SPEC +inf ignored', o and abs(o.linear.x - 0.5) < 1e-3, fmt(o, d))
        o, d = c.step(20.0, 0.5)
        check('SPEC above range_max ignored', o and abs(o.linear.x - 0.5) < 1e-3, fmt(o, d))
        o, d = c.step(0.3, 0.5, other=5.0, amin=math.radians(-90), amax=math.radians(15))
        check('partial-coverage scan still detects front obstacle', o and o.linear.x <= 1e-6, fmt(o, d))
        c.spin(1.0)
        o, d = c.step(5.0, 0.5, send_scan=False)
        check('stale scan -> fail safe stop, rotation kept', o and o.linear.x <= 1e-6 and abs(o.angular.z - 0.3) < 1e-3, fmt(o, d))
        o, d = c.step(5.0, 0.5)
        check('recovers after fresh scan', o and abs(o.linear.x - 0.5) < 1e-3, fmt(o, d))
        return finish(c, results)
    # --- fix 1: too-close readings
    o, d = c.step(0.05, 0.5)
    check('FIX1 below range_min (object on sensor) stops', o and o.linear.x <= 1e-6 and d is True, fmt(o, d))
    o, d = c.step(float('-inf'), 0.5)
    check('FIX1 -inf (too close, REP-117) stops', o and o.linear.x <= 1e-6 and d is True, fmt(o, d))
    o, d = c.step(None, 0.5, fn=lambda a: 0.05 if abs(a) < math.radians(1.5) else 5.0)
    check('FIX1 1-2 noisy close beams ignored', o and abs(o.linear.x - 0.5) < 1e-3, fmt(o, d))
    # --- fix 2: blind sensor / no coverage
    o, d = c.step(None, 0.5, fn=lambda a: float('nan'))
    check('FIX2 all NaN (blind) stops, rotation kept', o and o.linear.x <= 1e-6 and abs(o.angular.z - 0.3) < 1e-3 and d is True, fmt(o, d))
    o, d = c.step(None, -0.2, fn=lambda a: float('nan'))
    check('FIX2 blind still allows reverse', o and abs(o.linear.x + 0.2) < 1e-3, fmt(o, d))
    o, d = c.step(None, 0.5, fn=lambda a: float('inf'))
    check('FIX2 all +inf (open space) drives normally', o and abs(o.linear.x - 0.5) < 1e-3 and d is False, fmt(o, d))
    o, d = c.step(5.0, 0.5, other=0.3, amin=math.radians(-90), amax=math.radians(-35))
    check('FIX2 scan not covering cone stops', o and o.linear.x <= 1e-6 and d is True, fmt(o, d))
    o, d = c.step(5.0, 0.5)
    check('recovers to normal after blind', o and abs(o.linear.x - 0.5) < 1e-3 and d is False, fmt(o, d))
    o, d = c.step(0.3, 0.5, other=5.0, amin=math.radians(-90), amax=math.radians(15))
    check('partial-coverage scan still detects front obstacle', o and o.linear.x <= 1e-6, fmt(o, d))
    c.spin(1.0)  # let scan go stale (>0.5 s)
    o, d = c.step(5.0, 0.5, send_scan=False)
    check('stale scan -> fail safe stop, rotation kept', o and o.linear.x <= 1e-6 and abs(o.angular.z - 0.3) < 1e-3, fmt(o, d))
    finish(c, results)


SPEC_MODE = '--spec' in sys.argv


def finish(c, results):
    ok = True
    for name, passed, detail in results:
        ok &= passed
        print(f"[{'PASS' if passed else 'FAIL'}] {name}: {detail}")
    c.destroy_node(); rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
