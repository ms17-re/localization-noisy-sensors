#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source ros2_ws/install_standard/setup.bash
export MPLCONFIGDIR="$PWD/.mplconfig"
export ROS_LOG_DIR="$PWD/.ros/log"
python3 -m fault_localization.ros_benchmark --root outputs/fault_held_out_20261229 --rate 2
