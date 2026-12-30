#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source ros2_ws/install_standard/setup.bash
export MPLCONFIGDIR="$PWD/.mplconfig"
export ROS_LOG_DIR="$PWD/.ros/log"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p outputs/fault_validation_20261229
python3 scripts/probe_ros.py > outputs/fault_validation_20261229/environment.json
python3 -m pytest -q --basetemp outputs/fault_validation_20261229/pytest_tmp \
  | tee outputs/fault_validation_20261229/jazzy_pytest.txt
python3 scripts/rescore_recovery.py --root outputs/fault_held_out_20261229
python3 -m fault_localization.experiment summarize --root outputs/fault_held_out_20261229
cp outputs/fault_validation_20261229/environment.json docs/fault_environment.json
python3 scripts/publish_fault_report.py --root outputs/fault_held_out_20261229 \
  --followup outputs/fault_followup_20261229/recovery_followup/seed_200
