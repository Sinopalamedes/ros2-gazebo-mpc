#!/usr/bin/env bash
# Reviewable nominal-route baseline: all control/execution ROS components use Python.
set -eo pipefail
cd "$(dirname "$0")/.."
arguments=()
while test "$#" -gt 0; do
  case "$1" in
    --target)
      if test "$#" -lt 2; then echo "--target requires A, B or C" >&2; exit 2; fi
      case "$2" in A|B|C) ;; *) echo "Baseline target must be A, B or C" >&2; exit 2 ;; esac
      arguments+=(--target "$2");shift 2 ;;
    --gui|--rviz) arguments+=("$1");shift ;;
    *) echo "Baseline supports --target A|B|C, --gui and --rviz only" >&2; exit 2 ;;
  esac
done
unset VEHICLE_CONTROLLER_CONFIG RMW_FASTRTPS_PUBLICATION_MODE RMW_FASTRTPS_USE_QOS_FROM_XML
unset FASTDDS_BUILTIN_TRANSPORTS FASTDDS_DEFAULT_PROFILES_FILE FASTRTPS_DEFAULT_PROFILES_FILE
unset VEHICLE_STEP_SIZE
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export VEHICLE_PYTHON=python3
exec bash scripts/run_gazebo.sh --controller baseline --mpc-node python --mpc-core python \
  --guard python --mpc-transport inherit --mpc-publication inherit --xacro max_speed:=1.0 "${arguments[@]}"
