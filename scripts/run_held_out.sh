#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
set -u
export MPLCONFIGDIR="$PWD/.mplconfig"
export ROS_LOG_DIR="$PWD/.ros/log"
python3 -m fault_localization.experiment benchmark \
  --manifest configs/faults/held_out.json --policy configs/faults/policy.json \
  --out outputs/fault_held_out_20261229
