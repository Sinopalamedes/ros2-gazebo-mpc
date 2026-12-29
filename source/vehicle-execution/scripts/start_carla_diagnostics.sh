#!/usr/bin/env bash
# Read-only observer. Does not start, reset or stop CARLA/control.
set -eo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
STREAM="${1:?Usage: start_carla_diagnostics.sh absolute-stream-path [domain-id]}"
export ROS_DOMAIN_ID="${2:-147}"
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
LOGDIR="$ROOT/reports/ros-diagnostics-20261108"
mkdir -p "$LOGDIR"
LAYOUT="$LOGDIR/plotjuggler-live.xml"
if [[ ! -f "$LAYOUT" ]]; then echo "Generate diagnostic layouts with export_carla_diagnostics.py first" >&2; exit 2; fi
/usr/bin/python3 -c 'import rclpy; import vehicle_execution.ros.carla_diagnostics'
CHILDREN=()
trap 'if ((${#CHILDREN[@]})); then kill "${CHILDREN[@]}" 2>/dev/null || true; wait || true; fi' EXIT
/usr/bin/python3 -m vehicle_execution.ros.carla_diagnostics --stream "$STREAM" &
BRIDGE=$!
CHILDREN+=("$BRIDGE")
rviz2 -d "$ROOT/configs/carla-diagnostics.rviz" >"$LOGDIR/rviz.log" 2>&1 &
RVIZ=$!
CHILDREN+=("$RVIZ")
/opt/ros/jazzy/lib/plotjuggler/plotjuggler -n -l "$LAYOUT" --window_title 'P1 CARLA diagnostics' --buffer_size 300 --start_streamer 'ROS2 Topic Subscriber' >"$LOGDIR/plotjuggler.log" 2>&1 &
PLOT=$!
CHILDREN+=("$PLOT")
printf 'domain=%s bridge=%s rviz=%s plotjuggler=%s\n' "$ROS_DOMAIN_ID" "$BRIDGE" "$RVIZ" "$PLOT"
wait "$BRIDGE"
