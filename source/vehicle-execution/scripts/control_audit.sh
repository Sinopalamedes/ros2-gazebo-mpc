#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-85}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 scripts/reproduce_control_audit.py
