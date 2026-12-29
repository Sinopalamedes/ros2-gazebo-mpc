#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
python3 scripts/validate.py
python3 scripts/run_matrix.py --label final-gazebo
python3 scripts/run_matrix.py --label repeat-final-gazebo --cases normal_B normal_C
python3 scripts/check_processes.py
