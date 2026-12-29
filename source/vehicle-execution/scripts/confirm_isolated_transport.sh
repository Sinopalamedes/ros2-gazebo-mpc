#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=75 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
for item in four:UDPv4 five:inherit five:UDPv4; do
  profile="${item%%:*}";mode="${item##*:}"
  .venv-control/bin/python scripts/probe_python_transport.py --label "isolated-${profile}-${mode}-20261026" \
    --transport "$mode" --profile "$profile" --count 500
done
