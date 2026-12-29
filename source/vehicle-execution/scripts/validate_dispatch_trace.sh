#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY VEHICLE_MPC_NODE VEHICLE_MPC_CORE VEHICLE_GUARD_BACKEND VEHICLE_CONTROLLER_CONFIG VEHICLE_CONTROLLER
mkdir -p reports/dispatch-trace-20261026
.venv-control/bin/python -m unittest discover -s tests -v > reports/dispatch-trace-20261026/unit-tests.log 2>&1
tail -n 5 reports/dispatch-trace-20261026/unit-tests.log
for batch in 1 2 3 4 5; do
  .venv-control/bin/python scripts/request_trace_soak.py --batch "$batch" --batches 5 \
    --label dispatch-trace-20261026 --publication inherit
done
