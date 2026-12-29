#!/usr/bin/env bash
# 在含可选QP依赖的隔离环境中运行完整源码与ROS专项测试。
set -eo pipefail
cd "$(dirname "$0")/.."
python="${VEHICLE_PYTHON:-$PWD/.venv-control/bin/python}"
if ! test -x "$python"; then
  echo "Create .venv-control and install configs/control-requirements.txt first" >&2
  exit 2
fi
exec bash scripts/with_ros.sh "$python" scripts/validate.py
