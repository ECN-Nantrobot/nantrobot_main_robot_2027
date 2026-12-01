#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
set -u

rosdep update
sudo apt-get update
rosdep install --from-paths /nantrobot_ws/src --ignore-src --rosdistro jazzy -y

cd /nantrobot_ws
colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
