#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src:$PWD/scripts${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=74
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
mkdir -p reports/publication-trace-20261026
bash -n scripts/run_gazebo.sh
.venv-control/bin/python -m unittest discover -s tests -v > reports/publication-trace-20261026/unit-tests-ros.log 2>&1
tail -n 5 reports/publication-trace-20261026/unit-tests-ros.log
for batch in 1 2; do
  for mode in synchronous asynchronous; do
    .venv-control/bin/python scripts/request_trace_soak.py --batch "$batch" --batches 2 \
      --label "publication-${mode}-20261026" --publication "$mode"
  done
done
