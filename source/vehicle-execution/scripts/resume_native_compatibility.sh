#!/usr/bin/env bash
# Continue only cases not reached after the preserved four-state timeout.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY VEHICLE_MPC_NODE VEHICLE_MPC_CORE VEHICLE_GUARD_BACKEND VEHICLE_CONTROLLER
export VEHICLE_CONTROLLER_CONFIG="$PWD/configs/qp-actuator.json"
.venv-control/bin/python scripts/run_matrix.py --controller qp --label native-node-stage-20261026-qp-five --cases normal_B normal_C
unset VEHICLE_CONTROLLER_CONFIG
VEHICLE_MPC_NODE=cpp VEHICLE_MPC_CORE=cpp VEHICLE_GUARD_BACKEND=python \
  .venv-control/bin/python scripts/run_matrix.py --label native-node-stage-20261026-mixed --cases normal_C
