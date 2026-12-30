#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
set -u
export ROS_LOG_DIR="$PWD/.ros/log"
python3 scripts/stage_ros.py
cd ros2_ws
colcon build --build-base build_standard --install-base install_standard --packages-select fault_localization_ros
