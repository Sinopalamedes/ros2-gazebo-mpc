#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=74
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
mkdir -p reports/native-node-stage-20261026
bash -n scripts/run_gazebo.sh
bash scripts/build_cpp.sh > reports/native-node-stage-20261026/build.log 2>&1
.venv-control/bin/python -m unittest discover -s tests -v > reports/native-node-stage-20261026/unit-tests.log 2>&1
tail -n 5 reports/native-node-stage-20261026/unit-tests.log
export VEHICLE_MPC_NODE=cpp
export VEHICLE_MPC_CORE=cpp
export VEHICLE_GUARD_BACKEND=cpp
.venv-control/bin/python scripts/run_matrix.py --label native-node-stage-20261026-matrix
.venv-control/bin/python scripts/control_fault_probe.py --case mpc_pause --expect-protected-stop --label native-node-stage-20261026-mpc-pause
.venv-control/bin/python scripts/control_fault_probe.py --case bridge_pause --expect-protected-stop --label native-node-stage-20261026-bridge-pause
.venv-control/bin/python scripts/api_smoke.py --external-reference --label native-node-stage-20261026-http
.venv-control/bin/python scripts/control_lifecycle_probe.py --label native-node-stage-20261026-lifecycle
