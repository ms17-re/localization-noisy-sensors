#!/usr/bin/env bash
set -eo pipefail
bash scripts/build_ros.sh
bash scripts/recovery_followup.sh
bash scripts/validate_ros.sh
