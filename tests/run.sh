#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
export PYTHONPATH="$PWD:$PWD/ros2/automo_drive:$PWD/ros2/automo_navigation"
python3 -m unittest discover -s tests -v
mkdir -p .build
for test in bridge loopback; do
    c++ -std=c++11 -O2 -Wall -Wextra -Werror -I ESP32_ROS_Bridge/include -I foc \
        "tests/$test.cpp" -o ".build/$test"
    ".build/$test"
done
