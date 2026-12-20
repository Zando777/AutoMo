#!/bin/bash
# Run from the repo root in a sourced ROS 2 Jazzy environment.
set -eo pipefail
root="$PWD"
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cd "$work"
export ROS_DOMAIN_ID="${AUTOMO_TEST_DOMAIN:-114}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon build --base-paths "$root/ros2/automo_drive" "$root/ros2/automo_navigation"
source install/setup.bash
c++ -std=c++11 -fPIC -shared -I "$root/ESP32_ROS_Bridge/include" "$root/tests/sim_bridge.cpp" -o sim.so
python3 "$root/tests/ros_pty.py" "$work/sim.so" "${AUTOMO_SOAK_SECONDS:-0}"
PYTHONPATH="$root:$PYTHONPATH" python3 "$root/tests/sensor_check.py"
python3 "$root/tests/bmi160_check.py"
python3 "$root/tests/launch_check.py"
python3 "$root/tests/survey_check.py"
python3 "$root/tests/route_check.py"
