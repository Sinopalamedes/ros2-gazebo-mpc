"""P2 ownership of one CARLA/P1 child task, telemetry and persistent results."""
from copy import deepcopy
import json
import importlib.util
from pathlib import Path
import socket
import subprocess
import threading
import time
from uuid import uuid4
from .carla_controller_selection import CONTROLLERS


class CarlaRuntime:
    PROFILES={'straight':'carla-prius-baseline.json','curve':'carla-prius-curve.json',
              's_bend':'carla-prius-baseline.json','diamond':'carla-prius-baseline.json',
              'static_box':'carla-prius-baseline.json','static_wall':'carla-prius-baseline.json'}

    def __init__(self,root,p1,python):
        self.root=Path(root);self.root.mkdir(parents=True,exist_ok=True)
        self.p1,self.python=p1,python
        self.lock=threading.RLock();self.active=False;self.phase='idle'
        self.directory=None;self.process=None;self.result=None;self.reference=None
        self.samples=[];self.offset=0;self.received=0.;self.error=None;self.task_id=None
        self.worker=None;self.server_process=None;self.server_family=None
        self.planning=None;self.controller='baseline';self.observation_error=None;self.preparation_stage=None
        self.restore_terminal()

    def restore_terminal(self):
        paths=sorted(self.root.glob('*/result.json'),key=lambda p:p.stat().st_mtime,reverse=True)
        for path in paths[:100]:
            try:
                result=json.loads(path.read_text(encoding='utf-8'))
                if result.get('status') not in ('passed','failed','cancelled','blocked'):continue
                self.result=result;self.directory=path.parent;self.task_id=path.parent.name
                self.phase=result['status'];self.samples=result.get('samples',[])[-2000:]
                self.planning=result.get('planning');profile=result.get('profile',{})
                self.controller=profile.get('controller_selection',profile.get('controller','baseline'))
                if result.get('run_id'):
                    self.reference=dict(kind='reference',points=result.get('reference_world_rear_axle_m',[]),
                        **{k:result.get(k) for k in ('run_id','episode_id','action_id')})
                if self.phase in ('failed','blocked'):self.error=result.get('reason')
                return
            except (OSError,ValueError,TypeError):continue

    def start(self,profile,controller='baseline',global_planner='astar',policy='detour'):
        with self.lock:
            if profile not in self.PROFILES:raise ValueError('UNKNOWN_PROFILE')
            if controller not in CONTROLLERS:raise ValueError('UNKNOWN_CONTROLLER')
            if global_planner not in ('astar','dijkstra') or policy not in ('detour','stop'):raise ValueError('UNKNOWN_PLANNING_SELECTION')
            if self.active:raise ValueError('TASK_ALREADY_ACTIVE')
            self.active=True;self.phase='starting';self.error=None;self.result=None
            self.reference=None;self.samples=[];self.offset=0;self.received=0.
            self.planning=None;self.controller=controller;self.observation_error=None
            self.preparation_stage=None
            self.global_planner,self.policy=global_planner,policy
            self.task_id=uuid4().hex;self.directory=self.root/self.task_id
            self.worker=threading.Thread(target=self.execute,args=(profile,),daemon=True)
            self.worker.start()
            return self.task_id

    def prepare_family(self,profile):
        family='town' if profile in ('straight','curve') else 'generated'
        if self.server_family is not None and self.server_family!=family and self.server_process is not None:
            self.stop_owned_server()
        self.server_family=family

    def stop_owned_server(self):
        process=self.server_process
        if process is None:return
        if process.poll() is None:
            import os
            if os.name!='nt':raise ValueError('MANAGED_SERVER_RESTART_WINDOWS_ONLY')
            completed=subprocess.run(['taskkill','/PID',str(process.pid),'/T','/F'],capture_output=True,timeout=15,
                creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
            if completed.returncode!=0 and process.poll() is None:raise ValueError('MANAGED_SERVER_STOP_FAILED')
            process.wait(timeout=10)
            deadline=time.monotonic()+5.
            while True:
                try:
                    with socket.create_connection(('127.0.0.1',2450),timeout=.2):pass
                except OSError:break
                if time.monotonic()>deadline:raise ValueError('PORT_STILL_IN_USE_AFTER_OWNED_STOP')
                time.sleep(.1)
        self.server_process=None

    def ensure_server(self,profile):
        # The same OS lock also protects startup/reset from cooperating P1 CLIs.
        source=self.p1/'src/vehicle_execution/execution/carla_lease.py'
        spec=importlib.util.spec_from_file_location('_p2_control_lease',source)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        with module.control_lease():
            self.prepare_family(profile)
            return self._ensure_server()

    def _ensure_server(self):
        if self.server_process is not None and self.server_process.poll() is not None:
            self.server_process=None
        try:
            with socket.create_connection(('127.0.0.1',2450),timeout=1):return False
        except OSError:pass
        if self.server_process is not None:
            self.wait_server_ready()
            return False
        executable=self.p1/'.runtime/carla-0.9.15/WindowsNoEditor/CarlaUE4.exe'
        if not executable.is_file():raise ValueError('CARLA_SERVER_MISSING')
        self.server_process=subprocess.Popen([str(executable),'-carla-rpc-port=2450','-quality-level=Low',
            '-RenderOffScreen','-nosound','-ResX=960','-ResY=540'],cwd=executable.parent,
            creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
        self.wait_server_ready()
        return True

    def wait_server_ready(self):
        deadline=time.monotonic()+60
        while time.monotonic()<deadline:
            if self.server_process.poll() is not None:raise ValueError('CARLA_SERVER_EXITED')
            try:
                with socket.create_connection(('127.0.0.1',2450),timeout=1):
                    time.sleep(3);return
            except OSError:time.sleep(.5)
        raise ValueError('CARLA_SERVER_START_TIMEOUT')

    def execute(self,profile):
        try:
            if not self.python.is_file():raise ValueError('P1_CARLA_PYTHON_MISSING')
            owned=self.ensure_server(profile)
            import os
            env=os.environ.copy();env['PYTHONPATH']=os.pathsep.join((str(self.p1/'src'),str(Path(__file__).resolve().parents[2])))
            command=[str(self.python),'-m','feedback_agent.demo.carla_course_worker',
                     '--profile',str(self.p1/'configs'/self.PROFILES[profile]),'--output',str(self.directory),
                     '--scene',profile,'--controller',self.controller,'--global-planner',self.global_planner,'--policy',self.policy]
            if self.server_process is not None:command.append('--managed-server')
            # A cancellation during startup is applied as soon as P1 creates its task directory.
            with (self.root/(self.task_id+'.log')).open('xb') as log:
                self.process=subprocess.Popen(command,cwd=self.p1,env=env,stdout=log,stderr=subprocess.STDOUT,
                    creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
                self.watch_process(self.process,self.directory)
            with self.lock:
                if self.observation_error is None:self.read_stream()
                path=self.directory/'result.json'
                if not path.exists():raise ValueError('P1_EXIT_WITHOUT_RESULT_'+str(self.process.returncode))
                self.result=json.loads(path.read_text(encoding='utf-8'))
                self.planning=self.result.get('planning',self.planning)
                self.phase=self.result['status']
                if self.phase not in ('passed','cancelled'):self.error=self.result.get('reason')
        except Exception as exc:
            with self.lock:self.phase='blocked';self.error=str(exc)
            # Preserve control ownership even when display/IO parsing fails.
            if self.process is not None:
                while self.process.poll() is None:
                    try:
                        if self.directory.exists():(self.directory/'cancel.request').touch(exist_ok=True)
                    except OSError:pass
                    time.sleep(.1)
        finally:
            with self.lock:self.active=False

    def watch_process(self,process,directory):
        while process.poll() is None:
            with self.lock:
                if self.phase=='cancelling' and directory.exists():(directory/'cancel.request').touch(exist_ok=True)
                if self.observation_error is None:
                    try:self.read_stream()
                    except Exception as exc:
                        self.observation_error=str(exc);self.error='OBSERVATION_FAILED: '+str(exc)
                        self.phase='cancelling'
                        if directory.exists():(directory/'cancel.request').touch(exist_ok=True)
            time.sleep(.1)

    def cancel(self):
        with self.lock:
            if not self.active:raise ValueError('NO_ACTIVE_TASK')
            self.phase='cancelling'
            if self.directory is not None and self.directory.exists():
                (self.directory/'cancel.request').touch(exist_ok=True)

    def read_stream(self):
        if self.directory is None:return
        path=self.directory/'telemetry.ndjson'
        if not path.exists():return
        with path.open('rb') as handle:
            handle.seek(self.offset)
            for _ in range(100):
                line=handle.readline(2*1024*1024+1)
                if not line or not line.endswith(b'\n'):break
                event=json.loads(line);self.offset=handle.tell()
                if event.get('kind')=='preparation':self.preparation_stage=event['stage']
                elif event.get('kind')=='planning':self.planning=event['planning']
                elif event.get('kind')=='reference':self.reference=event
                elif event.get('kind')=='sample':
                    identity=tuple(event.get(k) for k in ('run_id','episode_id','action_id'))
                    if self.reference is not None and identity!=tuple(self.reference.get(k) for k in ('run_id','episode_id','action_id')):
                        raise ValueError('TELEMETRY_IDENTITY_MISMATCH')
                    if self.samples and event['frame']<=self.samples[-1]['frame']:raise ValueError('NONMONOTONIC_FRAME')
                    self.samples.append(event);self.samples=self.samples[-2000:];self.received=time.monotonic()
                    if self.phase=='starting':self.phase='running'

    def snapshot(self):
        with self.lock:
            meta={}
            if self.directory is not None:
                try:meta=json.loads((self.directory/'camera-meta.json').read_text())
                except (OSError,ValueError):pass
            return deepcopy(dict(backend='CARLA 0.9.15',phase=self.phase,active=self.active,error=self.error,
                task_id=self.task_id,reference=self.reference,samples=self.samples,result=self.result,
                planning=self.planning,controller=self.controller,observation_error=self.observation_error,
                preparation_stage=self.preparation_stage,
                managed_server=self.server_process is not None,server_family=self.server_family,
                live=bool(self.active and self.samples and time.monotonic()-self.received<1.),
                camera=meta,camera_live=bool(self.active and time.time()-meta.get('received_wall_s',0)<1.5),
                result_directory=str(self.directory) if self.directory else None))

    def close(self):
        if self.active:self.cancel()
        if self.worker is not None:self.worker.join(25.)
        return not self.active
