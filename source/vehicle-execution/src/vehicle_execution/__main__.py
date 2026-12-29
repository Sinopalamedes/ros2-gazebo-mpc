import argparse
import json
from pathlib import Path

from vehicle_execution.execution.engine import Execution
from vehicle_execution.observability.recording import Recorder, replay
from vehicle_execution.control import Config, State, create_controller
from vehicle_execution.control_contract import load_route_document


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=["run", "replay", "rerun"])
    parser.add_argument("--target", default="A")
    parser.add_argument("--output", default="runs")
    parser.add_argument("--run-dir")
    parser.add_argument("--at", type=float)
    parser.add_argument("--routes", help="External world-frame reference route JSON")
    parser.add_argument('--controller', choices=['baseline', 'qp'])
    parser.add_argument('--controller-config', help='QP settings JSON')
    args = parser.parse_args()
    if args.command == "replay":
        if not args.run_dir:
            parser.error("--run-dir required")
        print(json.dumps(replay(args.run_dir, args.at), indent=2))
        return
    engine = None
    previous = None
    if args.command == "rerun":
        if not args.run_dir:
            parser.error("--run-dir required")
        previous = replay(args.run_dir)
        manifest = previous["manifest"]
        if manifest["backend"] != "development_plant":
            parser.error("Gazebo rerun uses scripts/run_gazebo.sh; cannot substitute mathematical plant")
        if not manifest.get('reference_paths'):
            parser.error('old run has no recorded reference; provide a new run with explicit routes')
        engine = Execution(manifest["targets"], Config(**manifest["config"]), routes=manifest.get('routes', {}),
                           route_speeds=manifest.get('route_speeds_mps',{}))
        engine.state = State(**manifest["initial_state"])
        engine.initial_state = manifest["initial_state"]
        if len(manifest.get("action_plan", [])) != 1:
            parser.error("rerun currently requires a single navigation action")
        args.target = manifest["action_plan"][0]
    if engine is None:
        if not args.routes:
            parser.error('--routes required; generate inputs with scripts/generate_test_routes.py')
        routes,route_speeds = load_route_document(args.routes)
        engine = Execution(targets={name: path[-1] for name, path in routes.items()}, routes=routes,route_speeds=route_speeds)
    if previous:
        if args.controller and args.controller != manifest.get('controller_backend', 'baseline'):
            parser.error('rerun must preserve the recorded controller')
        if args.controller_config:
            parser.error('rerun uses recorded controller settings')
        engine.controller_name = manifest.get('controller_backend', 'baseline')
        engine.controller_settings = manifest.get('controller_settings', {})
    else:
        engine.controller_name = args.controller or 'baseline'
        engine.controller_settings = json.loads(Path(args.controller_config).read_text(encoding='utf-8')) if args.controller_config else {}
    engine.controller = create_controller(engine.controller_name, engine.controller_settings)
    if getattr(engine.controller,'requires_measured_steer',False):
        parser.error('measured steering mode requires real joint feedback; mathematical run/rerun unsupported')
    if hasattr(engine.controller, 'settings'):
        from dataclasses import asdict
        engine.controller_settings = asdict(engine.controller.settings)
    if previous:
        speeds=manifest.get('reference_desired_speeds_mps',[None])
        if not isinstance(speeds,list) or len(speeds)!=1:
            parser.error('rerun requires one recorded task speed')
        action = engine.follow_path('cli-1', engine.episode_id, args.target, manifest['reference_paths'][0],
                                   desired_speed_mps=speeds[0])
    else:
        action = engine.navigate_to("cli-1", engine.episode_id, args.target)
    recorder = Recorder(engine, args.output)
    trajectory = []
    for _ in range(1000):
        trajectory.append(engine.step())
        recorder.append(trajectory[-1])
        if not engine.active:
            break
    recorder.close("completed" if not engine.active else "interrupted")
    destination = recorder.directory
    status = engine.get_action(engine.episode_id, action["action_id"])
    result = {"status": status, "run_dir": str(destination)}
    if previous and previous["observation"]:
        old = previous["observation"]["vehicle_state"]
        result["final_position_delta_m"] = ((engine.state.x_m-old["x_m"])**2 + (engine.state.y_m-old["y_m"])**2)**0.5
    print(json.dumps(result, indent=2))
    if status["state"] != "succeeded":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
