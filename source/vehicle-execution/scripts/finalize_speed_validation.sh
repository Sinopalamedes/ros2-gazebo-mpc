#!/usr/bin/env bash
# Sequential verification, no parallel simulator loads or hidden retries.
set -eo pipefail
cd "$(dirname "$0")/.."
prefix="${1:-speed-tracking-iteration-20261026}"
settings="${2:-configs/baseline-arc.json}"
if [[ ! "$prefix" =~ ^[A-Za-z0-9_-]+$ ]]; then echo "Invalid report prefix" >&2; exit 2; fi
out="reports/$prefix"
test -d "$out"
if test -e "$out/final-validation-started"; then
  echo "Refusing repeated final validation" >&2; exit 2
fi
touch "$out/final-validation-started"
bash scripts/with_ros.sh .venv-control/bin/python -m unittest discover -s tests -v > "$out/unit-tests-linux-final.log" 2>&1
unset VEHICLE_CONTROLLER_CONFIG
ROS_DOMAIN_ID=79 python3 scripts/run_matrix.py --label "$prefix-default" --cases normal_A normal_B normal_C > "$out/default-console.log" 2>&1
for fault in mpc_pause bridge_pause; do
  ROS_DOMAIN_ID=79 VEHICLE_CONTROLLER_CONFIG="$PWD/$settings" \
    bash scripts/with_ros.sh python3 scripts/control_fault_probe.py --case "$fault" \
    --label "$prefix-$fault" --expect-protected-stop > "$out/$fault-console.log" 2>&1
done
python3 scripts/check_processes.py > "$out/process-audit.txt"
if test "$prefix" = speed-tracking-iteration-20261026; then python3 scripts/review_speed_tracking.py; fi
