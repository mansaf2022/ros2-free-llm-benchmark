#!/usr/bin/env bash
# Score one generated safety_stop package.
#
# Usage: harness/score.sh <path/to/safety_stop> [ROS_DOMAIN_ID] [verify flags...]
#   verify flags: --spec    original task spec only (12 checks)
#                 --extra   hidden lidar edge cases (6 checks)
#                 (none)    hardened behaviour (REP-117 fixes), for the hardened package
#
# Builds the package in a throw-away workspace, runs the package's own tests,
# starts the node, runs the independent black-box test and some runtime
# parameter checks. Requires ROS 2 Jazzy (tested on Ubuntu 24.04 / WSL2).
set -u
PKG_DIR="$(cd "$1" && pwd)"
export ROS_DOMAIN_ID="${2:-42}"
shift; [ $# -gt 0 ] && shift
HERE="$(cd "$(dirname "$0")" && pwd)"

set +u; source /opt/ros/jazzy/setup.bash; set -u
WS="$(mktemp -d /tmp/safety_stop_ws.XXXX)"
mkdir -p "$WS/src"
cp -r "$PKG_DIR" "$WS/src/safety_stop"
cd "$WS"

echo "=== $(basename "$(dirname "$PKG_DIR")") (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)"
colcon build --packages-select safety_stop 2>&1 | grep -E "Summary|Failed|ERROR" | head -5
colcon test --packages-select safety_stop > /dev/null 2>&1
echo "--- package's own tests:"
colcon test-result --all 2>&1 | grep -E "Summary"
colcon test-result --all --verbose 2>&1 | grep -E "^\s+<<< failure|AssertionError" | head -6

set +u; source install/setup.bash; set -u
ros2 run safety_stop obstacle_stop > "$WS/node.log" 2>&1 &
NODE_PID=$!
sleep 3
echo "--- independent live test:"
python3 "$HERE/verify_node.py" "$@"
echo "LIVE_EXIT=$?"

echo "--- runtime parameters:"
# The ros2 CLI daemon can miss a freshly started node on the first call; wait for discovery.
for _ in $(seq 1 20); do
  ros2 param list /obstacle_stop > /dev/null 2>&1 && break
  sleep 0.5
done
p() { echo -n "$1 -> "; ros2 param $2 2>&1 | tail -1; }
p "set stop_distance 0.4 (valid)"        "set /obstacle_stop stop_distance 0.4"
p "set stop_distance 1.5 (>= slow, bad)" "set /obstacle_stop stop_distance 1.5"
p "set slow_distance -1 (bad)"           "set /obstacle_stop slow_distance -1.0"
p "set scan_timeout 0.0 (bad)"           "set /obstacle_stop scan_timeout 0.0"
p "get stop_distance (expect 0.4)"       "get /obstacle_stop stop_distance"

kill -INT $NODE_PID 2>/dev/null; sleep 1
echo "--- node log (tracebacks):"
grep -E "Traceback|Exception" "$WS/node.log" | head -5 || true
echo "--- python lines (excluding standard lint tests):"
find src/safety_stop -name "*.py" -not -name "test_flake8.py" -not -name "test_pep257.py" \
  -not -name "test_copyright.py" | xargs wc -l | tail -1
rm -rf "$WS"
