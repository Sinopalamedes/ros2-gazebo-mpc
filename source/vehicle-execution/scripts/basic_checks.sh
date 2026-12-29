#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
python3 scripts/expand_description.py
python3 scripts/validate.py
python3 scripts/run_matrix.py --label "${1:?provide a new evidence label}"
