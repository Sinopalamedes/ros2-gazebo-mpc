#!/usr/bin/env bash
# 启动装配入口：生成模型 → Gazebo → 观测桥 → 执行保护 → MPC → 执行主节点。
# 本文件只管理参数、进程与退出清理，控制算法位于 Python 模块中。
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-121}"
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p runs/logs runs/instances
# 同一 ROS domain 不允许本项目重复启动；每次运行单独保存模型、配置和日志。
exec 9>"runs/instances/domain-${ROS_DOMAIN_ID}.lock"
if ! flock -n 9; then echo "ROS domain ${ROS_DOMAIN_ID} is already owned by another vehicle launch" >&2; exit 2; fi
runtime_dir=$(mktemp -d "$PWD/runs/instances/launch-XXXXXXXX")
export VEHICLE_RUNTIME_DIR="$runtime_dir"
export VEHICLE_LAUNCH_ID="$(basename "$runtime_dir")"
export GZ_PARTITION="$VEHICLE_LAUNCH_ID"
# Read-only ownership metadata for a P2-created experiment and its cleanup.
printf 'LAUNCH_ID=%s\nRUNTIME_DIR=%s\n' "$VEHICLE_LAUNCH_ID" "$VEHICLE_RUNTIME_DIR"
node_args=()
sim_args=(-s -r)
gui=false
rviz=false
rviz_config="configs/paths.rviz"
xacro_args=()
description_args=()
vehicle_model=demo
world_blocked=false
world_route_obstacle=false
road_scene=""
spawn_pose=()
controller="${VEHICLE_CONTROLLER:-baseline}"
controller_config="${VEHICLE_CONTROLLER_CONFIG:-}"
guard_backend="${VEHICLE_GUARD_BACKEND:-python}"
mpc_core="${VEHICLE_MPC_CORE:-python}"
mpc_node="${VEHICLE_MPC_NODE:-python}"
mpc_publication="${VEHICLE_MPC_PUBLICATION:-inherit}"
mpc_transport="${VEHICLE_MPC_TRANSPORT:-inherit}"
while test "$#" -gt 0; do
  case "$1" in
    --vehicle-model)
      if test "$#" -lt 2; then echo "--vehicle-model requires demo or limo" >&2; exit 2; fi
      vehicle_model="$2"; description_args+=(--vehicle-model "$2"); shift 2 ;;
    --road-scene)
      if test "$#" -lt 2 || ! test -f "$2"; then echo "--road-scene requires an existing JSON file" >&2; exit 2; fi
      road_scene="$(realpath "$2")"; shift 2 ;;
    --rviz-config)
      if test "$#" -lt 2 || ! test -f "$2"; then echo "--rviz-config requires an existing file" >&2; exit 2; fi
      rviz_config="$(realpath "$2")"; shift 2 ;;
    --world-blocked) world_blocked=true; shift ;;
    --spawn-pose)
      if test "$#" -lt 4; then echo "--spawn-pose requires x y yaw" >&2; exit 2; fi
      spawn_pose=("$2" "$3" "$4"); shift 4 ;;
    --world-route-obstacle) world_route_obstacle=true; shift ;;
    --position-tolerance)
      if test "$#" -lt 2; then echo "--position-tolerance requires metres" >&2; exit 2; fi
      description_args+=(--position-tolerance "$2"); shift 2 ;;
    --mpc-transport)
      if test "$#" -lt 2; then echo "--mpc-transport requires inherit or UDPv4" >&2; exit 2; fi
      mpc_transport="$2"; shift 2 ;;
    --mpc-node)
      if test "$#" -lt 2; then echo "--mpc-node requires python or cpp" >&2; exit 2; fi
      mpc_node="$2"; shift 2 ;;
    --mpc-publication)
      if test "$#" -lt 2; then echo "--mpc-publication requires inherit, synchronous or asynchronous" >&2; exit 2; fi
      mpc_publication="$2"; shift 2 ;;
    --mpc-core)
      if test "$#" -lt 2; then echo "--mpc-core requires python or cpp" >&2; exit 2; fi
      mpc_core="$2"; shift 2 ;;
    --guard)
      if test "$#" -lt 2; then echo "--guard requires python or cpp" >&2; exit 2; fi
      guard_backend="$2"; shift 2 ;;
    --controller)
      if test "$#" -lt 2; then echo "--controller requires baseline, stanley or qp" >&2; exit 2; fi
      controller="$2"; shift 2 ;;
    --controller-config)
      if test "$#" -lt 2; then echo "--controller-config requires a JSON file" >&2; exit 2; fi
      controller_config="$(realpath "$2")"; shift 2 ;;
    --rviz) rviz=true; shift ;;
    --gui) gui=true; shift ;;
    --xacro)
      if test "$#" -lt 2; then echo "--xacro requires name:=value" >&2; exit 2; fi
      xacro_args+=("$2"); shift 2 ;;
    *) node_args+=("$1"); shift ;;
  esac
done
case "$controller" in baseline|stanley|qp) ;; *) echo "Unknown controller: $controller" >&2; exit 2 ;; esac
case "$guard_backend" in python|cpp) ;; *) echo "Unknown guard backend: $guard_backend" >&2; exit 2 ;; esac
case "$mpc_core" in python|cpp) ;; *) echo "Unknown MPC core: $mpc_core" >&2; exit 2 ;; esac
case "$mpc_node" in python|cpp) ;; *) echo "Unknown MPC node: $mpc_node" >&2; exit 2 ;; esac
if test "$mpc_node" = cpp && { test "$controller" != baseline || test "$mpc_core" != cpp; }; then
  echo "Native MPC node requires --controller baseline --mpc-core cpp" >&2; exit 2
fi
case "$mpc_publication" in inherit|synchronous|asynchronous) ;; *) echo "Unknown MPC publication mode: $mpc_publication" >&2; exit 2 ;; esac
mpc_environment=()
case "$mpc_transport" in inherit|UDPv4) ;; *) echo "Unknown MPC transport: $mpc_transport" >&2; exit 2 ;; esac
if test "$mpc_transport" != inherit; then
  if test "${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" != rmw_fastrtps_cpp \
      || test -n "${FASTDDS_DEFAULT_PROFILES_FILE:-}" || test -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" \
      || test -e DEFAULT_FASTDDS_PROFILES.xml || test -e DEFAULT_FASTRTPS_PROFILES.xml; then
    echo "Explicit MPC transport requires rmw_fastrtps_cpp without XML participant profiles" >&2; exit 2
  fi
  cp -- configs/mpc-loopback-udp.xml "$runtime_dir/mpc-transport.xml"
  python3 scripts/cpp_manifest.py --validate-profile "$runtime_dir/mpc-transport.xml"
  # LOCALHOST RMW replaces transports. SYSTEM_DEFAULT preserves our loopback-only XML.
  mpc_environment+=("ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT"
                   "FASTRTPS_DEFAULT_PROFILES_FILE=$runtime_dir/mpc-transport.xml")
fi
printf '{"requested_transport":"%s","requested_publication":"%s"}\n' "$mpc_transport" "$mpc_publication" > "$runtime_dir/mpc-launch-settings.json"
if test "$mpc_publication" != inherit; then
  if test "${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" != rmw_fastrtps_cpp || test "${RMW_FASTRTPS_USE_QOS_FROM_XML:-0}" = 1; then
    echo "Explicit MPC publication requires rmw_fastrtps_cpp without XML QoS override" >&2; exit 2
  fi
  mpc_environment+=("RMW_FASTRTPS_PUBLICATION_MODE=${mpc_publication^^}")
fi
if test "$mpc_core" = cpp && test "$controller" != baseline; then echo "Native MPC core currently supports baseline only" >&2; exit 2; fi
python="${VEHICLE_PYTHON:-python3}"
if test "$controller" = qp; then python="${VEHICLE_PYTHON:-$PWD/.venv-control/bin/python}"; fi
if ! command -v "$python" >/dev/null; then echo "Controller Python is unavailable: $python" >&2; exit 2; fi
export VEHICLE_CONTROLLER="$controller"
export VEHICLE_GUARD_BACKEND="$guard_backend"
export VEHICLE_MPC_CORE="$mpc_core"
export VEHICLE_MPC_NODE="$mpc_node"
if test "$guard_backend" = cpp; then
  "$python" scripts/cpp_manifest.py --snapshot "$runtime_dir"
else
  "$python" scripts/cpp_manifest.py --python --snapshot "$runtime_dir"
fi
if test -n "$controller_config"; then
  cp -- "$controller_config" "$runtime_dir/controller-settings.json"
  export VEHICLE_CONTROLLER_CONFIG="$runtime_dir/controller-settings.json"
fi
if test "$mpc_core" = cpp; then
  "$python" scripts/cpp_manifest.py --snapshot-core "$runtime_dir"
fi
if test "$mpc_node" = cpp; then
  "$python" scripts/cpp_manifest.py --snapshot-node "$runtime_dir"
fi
set -- "${node_args[@]}"
world_args=(--step-size "${VEHICLE_STEP_SIZE:-0.001}")
if test "$vehicle_model" = limo; then world_args+=(--lidar); fi
if test "${#spawn_pose[@]}" -gt 0; then world_args+=(--spawn-pose "${spawn_pose[@]}"); fi
if test "$world_blocked" = true; then world_args+=(--blocked); fi
if test "$world_route_obstacle" = true; then world_args+=(--route-obstacle); fi
if test -n "$road_scene"; then
  cp -- "$road_scene" "$runtime_dir/road-scene.json"
  world_args+=(--road-scene "$runtime_dir/road-scene.json")
fi
for argument in "$@"; do
  if test "$argument" = blocked; then world_args+=(--blocked); fi
done
cleanup() {
  # 只清理本次 launch 标记所属进程，保留运行目录供事后审查。
  status=$?
  trap - EXIT INT TERM
  if ! "$python" scripts/cleanup_runtime.py --launch-id "$VEHICLE_LAUNCH_ID" --exclude "$$" > "$runtime_dir/cleanup.json"; then
    echo "Runtime cleanup incomplete: $runtime_dir/cleanup.json" >&2
    status=1
  fi
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
"$python" scripts/expand_description.py --output-dir "$runtime_dir" "${description_args[@]}" "${xacro_args[@]}"
# 独立测试输入生成器；执行源码只读取路线，不再从目标坐标自行生成。
# 用户传入 --routes 时直接使用外部参考文件，不生成默认测试路线。
external_routes=false
for argument in "$@"; do
  if test "$argument" = --routes || [[ "$argument" == --routes=* ]]; then external_routes=true; fi
done
if test "$external_routes" = false; then
  "$python" scripts/generate_test_routes.py --config "$runtime_dir/control-config.json" --output "$runtime_dir/test-routes.json"
fi
# 车辆使用 Xacro 展开的 URDF；world.sdf 只描述环境和仿真世界。
spawn_height=$(cat "$runtime_dir/spawn-height.txt")
"$python" scripts/generate_world.py --output "$runtime_dir/world.sdf" "${world_args[@]}"
spawn_orientation=$(cat "$runtime_dir/spawn-orientation.txt")
spawn_position=$(cat "$runtime_dir/spawn-position.txt")
setsid gz sim "${sim_args[@]}" "$runtime_dir/world.sdf" 9>&- > "$runtime_dir/gazebo.log" 2>&1 &
sim_pid=$!
# Display clients do not own the simulation server lifetime.
if test "$gui" = true; then
  setsid gz sim -g --gui-config "$PWD/configs/demo-gui.config" 9>&- > "$runtime_dir/gazebo-gui.log" 2>&1 &
  gui_pid=$!
fi
# Gazebo converts the maintained URDF internally; no vehicle SDF is authored.
spawned=false
for attempt in {1..30}; do
  if gz service -s /world/vehicle_execution/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 2000 --req "sdf_filename: \"$runtime_dir/vehicle.urdf\", name: \"vehicle\", pose: {position: {$spawn_position, z: $spawn_height}, $spawn_orientation}" 2>> "$runtime_dir/spawn.log" | grep -q 'data: true'; then
    spawned=true
    break
  fi
  sleep 0.2
done
if test "$spawned" != true; then echo "URDF spawn failed" >&2; exit 1; fi
bridge_executable="$(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge"
test -x "$bridge_executable"
sensor_args=()
if test "$vehicle_model" = limo; then sensor_args+=('/vehicle/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'); fi
setsid "$bridge_executable" 9>&- "${sensor_args[@]}" \
  '/vehicle/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
  '/vehicle/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model' \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' > "$runtime_dir/bridge.log" 2>&1 &
bridge_pid=$!
if test "$vehicle_model" = limo; then
  setsid "$python" -m vehicle_execution.observability.lidar_node 9>&- > "$runtime_dir/lidar.log" 2>&1 &
  # Rendering can prepare meshes before its first scan. Start observation
  # supervision only after this owned sensor has produced actual data.
  for ((sensor_wait=0; sensor_wait<300; sensor_wait++)); do
    if test -s "$runtime_dir/lidar-observation.json"; then break; fi
    if ! kill -0 "$sim_pid" 2>/dev/null; then echo "Simulation exited during lidar startup" >&2; exit 2; fi
    sleep .2
  done
  if ! test -s "$runtime_dir/lidar-observation.json"; then echo "Lidar startup deadline" >&2; exit 2; fi
fi
# 桥接器只接入观测/时钟；控制由独立保护节点通过 Gazebo Transport 下发。
if test "$guard_backend" = cpp; then
  setsid "$runtime_dir/vehicle-actuator-guard" 9>&- > "$runtime_dir/actuator.log" 2>&1 &
else
  setsid "$python" -m vehicle_execution.ros.actuator_guard 9>&- > "$runtime_dir/actuator.log" 2>&1 &
fi
guard_pid=$!
if test "${1:-}" = --probe; then
  shift
  "$python" -m vehicle_execution.ros.probe "$@"
else
  # MPC 和执行主节点分别启动，visualization/RViz 为可选观察组件。
  if test "$mpc_node" = cpp; then
    setsid env "${mpc_environment[@]}" "$runtime_dir/vehicle-mpc-node" 9>&- > "$runtime_dir/mpc.log" 2>&1 &
  else
    setsid env "${mpc_environment[@]}" "$python" -m vehicle_execution.ros.mpc_node 9>&- > "$runtime_dir/mpc.log" 2>&1 &
  fi
  mpc_pid=$!
  if test "$rviz" = true; then
    setsid "$python" -m vehicle_execution.observability.visualization 9>&- > "$runtime_dir/visual.log" 2>&1 &
    visual_pid=$!
    cp -- "$rviz_config" "$runtime_dir/overview.rviz"
    setsid rviz2 -d "$runtime_dir/overview.rviz" --ros-args -p use_sim_time:=true 9>&- > "$runtime_dir/rviz.log" 2>&1 &
    rviz_pid=$!
    setsid "$python" -m vehicle_execution.ros.vehicle_node --keep-alive "$@" 9>&- &
    node_pid=$!
    while kill -0 "$node_pid" 2>/dev/null; do
      if ! kill -0 "$guard_pid" 2>/dev/null; then echo "Actuator guard exited" >&2; exit 1; fi
      sleep 0.1
    done
    if ! kill -0 "$node_pid" 2>/dev/null; then wait "$node_pid"; fi
  else
    setsid "$python" -m vehicle_execution.ros.vehicle_node "$@" 9>&- &
    node_pid=$!
    while kill -0 "$node_pid" 2>/dev/null; do
      if ! kill -0 "$guard_pid" 2>/dev/null; then echo "Actuator guard exited" >&2; exit 1; fi
      sleep 0.1
    done
    wait "$node_pid"
  fi
fi
