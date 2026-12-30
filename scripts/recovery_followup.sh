#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source ros2_ws/install_standard/setup.bash
export MPLCONFIGDIR="$PWD/.mplconfig"
export ROS_LOG_DIR="$PWD/.ros/log"
mkdir -p outputs/fault_validation_20261229
run=outputs/fault_followup_20261229/recovery_followup/seed_200
if [ ! -f "$run/experiment.json" ]; then
  python3 -m fault_localization.experiment run \
    --experiment configs/faults/recovery_followup.json --seed 200 \
    --policy configs/faults/policy.json --out "$run" \
    > outputs/fault_validation_20261229/recovery_followup_stdout.json
fi
python3 -m fault_localization.ros_benchmark --run "$run" --rate 2
