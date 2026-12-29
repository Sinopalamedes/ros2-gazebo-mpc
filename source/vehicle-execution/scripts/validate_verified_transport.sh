#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY VEHICLE_MPC_NODE VEHICLE_MPC_CORE VEHICLE_GUARD_BACKEND VEHICLE_CONTROLLER_CONFIG VEHICLE_CONTROLLER
unset FASTDDS_BUILTIN_TRANSPORTS
mkdir -p reports/transport-verified-20261026
bash scripts/build_cpp.sh > reports/transport-verified-20261026/build.log 2>&1
.venv-control/bin/python -m unittest discover -s tests -v > reports/transport-verified-20261026/unit-tests.log 2>&1
tail -n 5 reports/transport-verified-20261026/unit-tests.log
.venv-control/bin/python scripts/audit_mpc_transport.py --output reports/transport-verified-20261026/actual-transport.json \
  > reports/transport-verified-20261026/observer.log 2>&1 &
observer_pid=$!
observer_done=false
trap 'if test "$observer_done" = false; then kill "$observer_pid" 2>/dev/null || true; wait "$observer_pid" 2>/dev/null || true; fi' EXIT
for batch in 1 2 3; do
  for mode in inherit UDPv4; do
    .venv-control/bin/python scripts/request_trace_soak.py --batch "$batch" --batches 3 \
      --label "transport-verified-${mode}-20261026" --publication inherit --transport "$mode"
  done
  if test "$batch" = 1; then
    wait "$observer_pid"
    observer_done=true
  fi
done
trap - EXIT
