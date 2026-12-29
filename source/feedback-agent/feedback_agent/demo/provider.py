"""Independent owned P1 host. Explicit SIGTERM closes only this provider instance."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
from contextlib import nullcontext
from .background_display import background_display

from .gazebo import run_case, P2
from .gazebo_scenarios import load_suite, save
from .road_scenarios import ROAD_WORLDS, load_road_scene

TARGETS = {'A': [8., 3.], 'B': [10., 5.], 'C': [4., 0.]}


def process_stamp(pid):
    return Path('/proc', str(pid), 'stat').read_text().rsplit(')', 1)[1].split()[19]


class ProviderHooks:
    provider_only = True

    def __init__(self, gui=True, targets=None):
        self.stopping = threading.Event(); self.gui = gui
        self.targets=targets or TARGETS
        self.launch = None

    def ready(self, adapter, identity, output):
        if self.gui:
            profile = json.loads((output / 'profile.json').read_text())
            environment = os.environ.copy(); environment['GZ_PARTITION'] = profile['launch_id']
            try:
                camera = subprocess.run(['bash', '-lc',
                    'source /opt/ros/jazzy/setup.bash\n'
                    'gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 2000 --req \'data: "vehicle"\'\n'
                    'gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 2000 --req \'x: -0.7, y: -0.7, z: 0.5\''],
                    env=environment, capture_output=True, text=True, timeout=12)
                (output / 'camera.log').write_text(camera.stdout + camera.stderr)
            except (OSError, subprocess.TimeoutExpired) as error:
                (output / 'camera.log').write_text('Optional camera setup unavailable: ' + type(error).__name__)
        save(output / 'provider-ready.json', dict(identity=identity, url=adapter.transport.base_url,
             display=os.environ.get('DISPLAY'),controller=json.loads((output/'scenario.json').read_text()).get('controller','baseline'),
             ros_domain=json.loads((output/'launch-command.json').read_text())['ros_domain_id'],
             targets=self.targets, world=json.loads((output/'scenario.json').read_text())['world'],
             directory=str(output), pid=os.getpid(), process_stamp=process_stamp(os.getpid())))

    def execute(self, adapter, monitor):
        while not self.stopping.wait(.25):
            if self.launch is not None and self.launch.poll() is not None:
                return dict(state='host_failed',reason='P1_LAUNCH_EXITED',
                            launch_exit=self.launch.returncode,stop_verified=False)
        return dict(state='host_stopped', reason='OPERATOR_STOP', stop_verified=False)

    def finished(self, result): pass
    def close(self): pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--rviz-config', type=Path)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--controller',choices=('baseline','stanley'),default='baseline')
    parser.add_argument('--domain',type=int,default=146)
    parser.add_argument('--world', choices=('empty','route-obstacle',*ROAD_WORLDS), default='empty')
    parser.add_argument('--spawn-pose',type=float,nargs=3)
    args = parser.parse_args()
    if not 0<=args.domain<=232:parser.error('INVALID_ROS_DOMAIN')
    bundle=None;registry=TARGETS
    if args.world in ROAD_WORLDS:
        bundle=load_road_scene(P2/'examples/maps',args.world,vehicle_profile='limo')
        registry={'A':bundle['goal_xy_m']}
    hooks = ProviderHooks(gui=not args.headless,targets=registry)
    signal.signal(signal.SIGTERM, lambda *_: hooks.stopping.set())
    signal.signal(signal.SIGINT, lambda *_: hooks.stopping.set())
    case = next(c for c in load_suite(P2 / 'examples/gazebo/suite.json') if c['id'] == 'left-curve')
    case['world']=args.world
    case['vehicle_model']='limo'
    case['step_size_s']=.002
    case['controller']=args.controller
    if args.spawn_pose is not None:case['spawn_pose']=args.spawn_pose
    if bundle is not None:case['goal_xy_m']=bundle['goal_xy_m']
    with (nullcontext() if args.headless else background_display(args.output.parent/(args.output.name+'-display'))):
        result=run_case(args.output, case, domain=args.domain, gui=not args.headless, rviz_config=args.rviz_config,
                        hooks=hooks, targets=registry,road_scene_bundle=bundle)
    return 1 if result.get('state') in ('host_failed','experiment_error') else 0


if __name__ == '__main__': raise SystemExit(main())
