#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source ros2_ws/install_standard/setup.bash
export MPLCONFIGDIR="$PWD/.mplconfig"
export ROS_LOG_DIR="$PWD/.ros/log"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -m pytest tests/test_ros_adapter.py -q
python3 -m fault_localization.ros_benchmark --run outputs/fault_held_out_20261229/healthy/seed_100 --rate 2
