#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY VEHICLE_MPC_NODE VEHICLE_MPC_CORE VEHICLE_GUARD_BACKEND VEHICLE_CONTROLLER_CONFIG VEHICLE_CONTROLLER
unset FASTDDS_BUILTIN_TRANSPORTS
mkdir -p reports/transport-trace-20261026
bash -n scripts/run_gazebo.sh
for batch in 1 2 3; do
  for mode in inherit UDPv4; do
    .venv-control/bin/python scripts/request_trace_soak.py --batch "$batch" --batches 3 \
      --label "transport-${mode}-20261026" --publication inherit --transport "$mode"
  done
done
