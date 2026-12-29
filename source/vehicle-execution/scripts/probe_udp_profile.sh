#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=74
mkdir -p reports/udp-profile-20261026-prototype
bash -n scripts/run_gazebo.sh
bash scripts/run_gazebo.sh --mpc-transport UDPv4 --controller qp \
  --controller-config configs/qp-actuator.json --target C > reports/udp-profile-20261026-prototype/runner.log 2>&1
