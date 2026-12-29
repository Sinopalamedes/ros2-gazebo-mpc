"""Persistent P2 lifecycle. Provider, tasks and presentation have separate owners."""
from copy import deepcopy
from datetime import datetime, timezone
import json
import hashlib
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import threading
import time
from uuid import uuid4

from .provider import TARGETS, process_stamp
from .gazebo_scenarios import open_transports, save
from .result_store import ResultStore
from .window_feed import WindowFeed
from .trajectory_view import navigation_plot, restore_plot, project as project_tracking
from . import tracking_quality
from .road_scenarios import ROAD_WORLDS
from ..execution.transport import HttpTransport
from ..execution.process_transport import ProcessTransport
from ..execution.p1 import P1Adapter
from ..planning.search import search
from ..planning.candidates import candidates
from ..planning.navigation import ALGORITHMS, options as navigation_options, plan as navigation_plan
from ..planning.road_network import lanelet_network, route as road_route
from ..planning.geometry import digest
from ..planning.lanelet_preview import local_preview
from ..planning.reference import ReferenceCatalog
from ..decision.baseline import run_baseline, SupervisorConfig
from ..domain.budget import Budget
from ..planning.road_reference import mission_seconds
from ..domain.tasks import Task
from ..state import ObservationMonitor


class Journal:
    def __init__(self, stream, owner): self.stream, self.owner = stream, owner
    def write(self, value):
        event=json.loads(value)
        event.update(recorded_wall_time_ns=time.time_ns(),recorded_monotonic_ns=time.monotonic_ns())
        self.stream.write(json.dumps(event,ensure_ascii=False,allow_nan=False)+'\n'); self.stream.flush()
        self.owner.publish(event)
    def flush(self): self.stream.flush()


class Runtime:
    def __init__(self, root, *, rviz_config=None, headless=False, ros_domain=146):
        if type(ros_domain) is not int or not 0<=ros_domain<=232:
            raise ValueError('INVALID_ROS_DOMAIN')
        self.ros_domain=ros_domain
        self.controller='baseline'
        self.root = Path(root).resolve(); self.root.mkdir(parents=True, exist_ok=True)
        self.store = ResultStore(self.root)
        package = Path(__file__).resolve().parents[1]
        self.source_manifest = {str(p.relative_to(package)): hashlib.sha256(p.read_bytes()).hexdigest()
                                for p in sorted(package.rglob('*.py'))}
        self.rviz_config, self.headless = rviz_config, headless
        self.lock = threading.RLock(); self.jobs = queue.Queue()
        self.cancelled = threading.Event(); self.closed = threading.Event()
        self.clients = []; self.monitor = None; self.feed = None; self.cached_frames = {}; self.cached_stamps = {}
        self.info = None; self.inputs = None; self.config = None
        self.connected = False; self.busy = False; self.task_running = False
        self.safe = not (self.root / 'active-task.json').exists()
        self.phase = 'P2待命 · P1未连接'; self.error = None if self.safe else '上次任务未确认结束；请停止P1后重置'
        self.current_id = None; self.running_view = None; self.selected = None
        self.last_environment = None; self.last_result = None
        self.planned = None; self.pause_requested = False; self.paused_ticket = None; self.world = "empty"
        self.navigation = None
        self.navigation_state = 'idle'
        self.navigation_request_key = None
        from .configuration import examples
        self.navigation_scene_examples=examples()
        examples=Path(__file__).resolve().parents[2]/'examples/maps'
        self.navigation_examples={'karlsruhe':json.loads((examples/'karlsruhe-route.json').read_text(encoding='utf-8'))}
        ticket = self.root / "paused-task.json"
        if ticket.exists(): self.paused_ticket = json.loads(ticket.read_text(encoding="utf-8"))
        history = self.store.list()
        self.display = restore_plot(self.store,self.store.load(history[0]['task_id'])) if history else None
        if self.display:
            directory = self.store.directory(self.display['task_id'])
            for key in ('gazebo', 'rviz'):
                p = directory / (key + '.jpg')
                if p.exists():
                    self.cached_frames[key] = p.read_bytes()
                    self.cached_stamps[key] = self.display.get('frames', {}).get(key, {}).get('captured_at')
        p = self.root / 'provider.json'
        if p.exists():
            self.info = json.loads(p.read_text(encoding='utf-8'))
            recorded_world=self.info.get('world')
            if recorded_world in ('empty','route-obstacle',*ROAD_WORLDS):self.world=recorded_world
        self.thread = threading.Thread(target=self.work, daemon=True)
        self.thread.start()

    def command(self, action, arguments=None):
        arguments = dict(arguments or {})
        with self.lock:
            if self.closed.is_set(): raise ValueError('P2_CLOSED')
            if action in ('cancel', 'stop_p1') and self.task_running:
                if arguments.get('task_id') != self.current_id: raise ValueError('TASK_ID_CHANGED')
                self.pause_requested = action == 'stop_p1'
                self.cancelled.set(); self.phase = 'STOPPING_AND_VERIFYING'; return
            if action == 'provider_event':
                if (not self.task_running or arguments.get('task_id') != self.current_id or not self.running_view
                        or self.running_view.get('task_id') != self.current_id or not self.running_view.get('action_id')):
                    raise ValueError('NO_BOUND_ACTION')
                action_id = self.running_view['action_id']; task_id = self.current_id; info = deepcopy(self.info)
                def event():
                    value = dict(source='operator_test',method='cancel_action',action_id=action_id)
                    try:value['result']=HttpTransport(info['url'],timeout_s=2)('cancel_action',dict(
                        request_id=uuid4().hex,episode_id=info['identity']['episode_id'],action_id=action_id))
                    except Exception as error:value['error']=str(error)
                    save(self.store.directory(task_id)/'provider-test-event.json',value)
                threading.Thread(target=event,daemon=True).start();return
            if action == 'history': self.selected = restore_plot(self.store,self.store.load(arguments.get('task_id'))); return
            if self.busy: raise ValueError('OPERATION_BUSY_CANCEL_FIRST')
            if action == 'new':
                if not self.safe: raise ValueError('STOP_UNVERIFIED')
                self.display = self.selected = self.planned = None; self.paused_ticket=None
                self.navigation = None
                self.navigation_state = 'idle'
                (self.root/'paused-task.json').unlink(missing_ok=True)
                self.phase = 'NEW_TASK_READY'; return
            if action == 'resume':
                if not self.paused_ticket or not self.safe or not self.connected: raise ValueError('NO_SAFE_PAUSED_TASK')
                if self.paused_ticket['identity'] != self.info['identity']: raise ValueError('PAUSED_INSTANCE_CHANGED')
                arguments=dict(targets=self.paused_ticket['remaining'],resume_of=self.paused_ticket['task_id'],
                               navigation=self.paused_ticket.get('navigation'))
                self.planned=None
                action='start'
            if action == 'navigation_start':
                candidate=self.navigation
                if not candidate or candidate.get('plan_id')!=arguments.get('plan_id'):
                    raise ValueError('NO_EXECUTABLE_NAVIGATION_PLAN')
                readiness=self.navigation_readiness()
                if not readiness['ready']:raise ValueError(readiness['code'])
                self.current_id=uuid4().hex; self.cancelled.clear(); self.pause_requested=False; self.task_running=True
                self.busy=True; self.error=None; self.selected=None; self.phase='NAVIGATION_START'
                bound=deepcopy(candidate);points=['nav-'+candidate['plan_id']]
                if candidate.get('road_scene_sha256'):
                    goals=candidate['waypoints']
                    points+=['nav-'+candidate['plan_id']+'-'+str(i) for i in range(1,len(goals))]
                    bound['segment_targets']=dict(zip(points,goals))
                self.jobs.put(('start',dict(targets=points,navigation=bound)))
                return
            if action not in ('connect','launch','start','plan','navigation_plan','navigation_prepare','show_viewers','reset','stop_p1','close_p1','exit','verify'):
                raise ValueError('INVALID_OPERATION')
            if action in ('plan','start') and not arguments.get('navigation'):
                if self.world in ROAD_WORLDS:raise ValueError('ROAD_SCENE_USE_NAVIGATION_ENDPOINTS')
                if not self.connected or not self.safe or not self.monitor or not self.monitor.snapshot().get('usable'):
                    raise ValueError('P1_NOT_READY_OR_STOP_UNVERIFIED')
                points=arguments.get('targets') or [arguments.get('target')]
                if not isinstance(points,list) or not 1<=len(points)<=3 or len(set(points))!=len(points) or any(p not in TARGETS for p in points):
                    raise ValueError('INVALID_TARGET_SEQUENCE')
                registered=self.info.get('targets',{'A':TARGETS['A'],'B':TARGETS['B']})
                if any(p not in registered for p in points):raise ValueError('P1_TARGET_REGISTRY_OLD_EXPLICIT_RESET_REQUIRED')
                if action=='start' and arguments.get('candidate_id'):
                    if not self.planned or self.planned['identity']!=self.info['identity']:raise ValueError('PLAN_INSTANCE_CHANGED')
                    match=next((c for c in self.planned['candidates'] if c['id']==arguments['candidate_id'] and c['feasible']),None)
                    if match is None:raise ValueError('INVALID_CANDIDATE')
                    if points!=self.planned['requested']:raise ValueError('GOALS_CHANGED_REPLAN')
                    observed=self.monitor.snapshot()['observation']['vehicle_state']
                    if math.dist([observed['x_m'],observed['y_m']],self.planned['start_pose'][:2])>.1:raise ValueError('PLAN_START_MOVED')
                    points=match['order']
                elif action=='start' and self.planned:
                    raise ValueError('SELECT_VALID_CANDIDATE_OR_NEW_TASK')
                arguments['targets']=points
                if action=='start':
                    self.current_id=uuid4().hex;self.cancelled.clear();self.pause_requested=False;self.task_running=True
            elif action=='start':
                if not self.monitor or not self.monitor.snapshot().get('usable'):raise ValueError('P1_NOT_READY')
                self.current_id=uuid4().hex;self.cancelled.clear();self.pause_requested=False;self.task_running=True
            if action=='exit' and not self.safe:raise ValueError('STOP_UNVERIFIED_CLOSE_P1_FIRST')
            if action in ('reset','launch'):
                world=arguments.get('world',self.world)
                if world not in ('empty','route-obstacle',*ROAD_WORLDS):raise ValueError('INVALID_WORLD')
                arguments['world']=world
            if action in ('navigation_plan','navigation_prepare','reset','launch','close_p1'):
                key=arguments.get('request_key') if action in ('navigation_plan','navigation_prepare') else None
                if key is not None and (not isinstance(key,str) or not 1<=len(key)<=64):raise ValueError('INVALID_PREVIEW_REQUEST_KEY')
                self.navigation=None
                self.navigation_state='planning' if action in ('navigation_plan','navigation_prepare') else 'invalidated'
                self.navigation_request_key=key
            self.busy=True;self.error=None;self.selected=None;self.phase=action.upper()
            self.jobs.put((action,arguments))

    def snapshot(self):
        with self.lock:
            visible=self.selected or self.running_view or self.display
            if self.task_running and (not self.running_view or self.running_view.get('task_id')!=self.current_id):
                visible=dict(task_id=self.current_id,state='starting',reason='PREPARING_EXECUTION',
                             identity=None if not self.info else self.info.get('identity'),action_id=None,
                             events=[],decisions=[],reference=[],trajectory=[],points=[])
            state = dict(phase=self.phase, error=self.error, busy=self.busy, connected=self.connected,
                         safe=self.safe, task_running=self.task_running, current_task_id=self.current_id,
                         task=deepcopy(visible),
                         history=self.store.list(), targets=TARGETS, closed=self.closed.is_set(),
                         plans=deepcopy(self.planned),paused=deepcopy(self.paused_ticket),world=self.world,
                         known_obstacles=(self.inputs or {}).get('known_obstacles',[]))
            state['navigation']=deepcopy(self.navigation)
            state['navigation_state']=self.navigation_state
            state['navigation_request_key']=self.navigation_request_key
            state['navigation_default_goal']=(self.inputs or {}).get('goal_xy_m')
            state['vehicle_profile']=(self.inputs or {}).get('vehicle',{}).get('profile_id')
            state['controller']=self.controller
            state['algorithms']=ALGORITHMS
            state['navigation_examples']=self.navigation_examples
            state['navigation_scene_examples']=self.navigation_scene_examples
            state['navigation_dispatch']=self.navigation_readiness()
            monitor = self.monitor
        sample = monitor.snapshot() if monitor else {}
        state['observation'] = sample.get('observation')
        state['observation_fresh'] = self.connected and sample.get('usable') is True
        state['identity'] = None if not self.info else self.info.get('identity')
        state['tracking']=project_tracking(state['task'],state['navigation'],state['observation'],
            state['observation_fresh'],state['identity'],running=state['task_running'],history=self.selected is not None)
        if not state['task_running'] and self.selected is None and state['navigation_state'] in ('planning','failed','invalidated'):
            state['tracking']=dict(mode=state['navigation_state'],global_path=[],local_path=[],actual_path=[],reference_path=[],vehicle=None)
        return state

    def navigation_readiness(self):
        """Shared read-only dispatch gate for UI explanation and command validation."""
        candidate=self.navigation
        def blocked(code,message,**evidence):return dict(ready=False,code=code,message=message,**evidence)
        if self.busy:return blocked('OPERATION_BUSY_CANCEL_FIRST','任务或操作执行中，请等待结束或先停止并核验。')
        if not candidate:return blocked('NO_EXECUTABLE_NAVIGATION_PLAN','尚未规划，请先连接或启动P1，再从车辆当前位置规划。')
        if candidate.get('scope')!='runtime':return blocked('NO_EXECUTABLE_NAVIGATION_PLAN','城市样例仅离线预览，未与Gazebo世界对齐，不能下发。')
        if candidate.get('status')!='found':return blocked('NO_EXECUTABLE_NAVIGATION_PLAN','未找到通过检查的路径；请查看规划拒绝原因。')
        sample=self.monitor.snapshot() if self.monitor else {}
        road=(self.inputs or {}).get('road_scene')
        if road and candidate.get('road_scene_sha256')!=road['scene_sha256']:
            return blocked('NAVIGATION_RUNTIME_CHANGED_OR_NOT_READY','道路场景版本不一致，请重新规划。')
        if (not self.connected or not self.safe or not sample.get('usable') or not self.info or not self.inputs
                or candidate.get('identity')!=self.info['identity']
                or candidate.get('map_sha256')!=digest(self.inputs['map'])
                or candidate.get('vehicle_sha256')!=digest(self.inputs['vehicle'])):
            return blocked('NAVIGATION_RUNTIME_CHANGED_OR_NOT_READY','P1未就绪、停稳未确认，或实例/地图/车辆包络已变化，请重连并重新规划。')
        observed=sample['observation']['vehicle_state']
        position_error=math.dist([observed['x_m'],observed['y_m']],candidate['start_pose'][:2])
        yaw_error=abs(math.remainder(observed['yaw_rad']-candidate['start_pose'][2],2*math.pi))
        if observed['speed_mps']>self.config['stop_speed'] or position_error>.1 or yaw_error>.1:
            return blocked('NAVIGATION_START_CHANGED_REPLAN','规划起点与车辆位置/航向不一致，或车辆未停稳。勾选“使用P1实时起点”后重新规划；不会自动复位车辆。',
                           position_error_m=position_error,yaw_error_rad=yaw_error)
        return dict(ready=True,code='READY',message='可以下发：P1已就绪，地图/车辆包络和真实起点检查通过。',
                    position_error_m=position_error,yaw_error_rad=yaw_error)

    def frames(self):
        feed = self.feed
        if feed is not None:
            for key in ('gazebo', 'rviz'):
                frame, stamp = feed.last_frame(key)
                if frame:
                    self.cached_frames[key] = frame
                    self.cached_stamps[key] = stamp
        return dict(self.cached_frames)

    def image(self, key):
        if key not in ('gazebo', 'rviz'): raise ValueError('INVALID_FRAME_KEY')
        if self.selected:
            p = self.store.directory(self.selected['task_id']) / (key + '.jpg')
            return p.read_bytes() if p.exists() else None
        if self.feed:
            frame,stamp=self.feed.last_frame(key)
            if frame:
                self.cached_frames[key]=frame
                self.cached_stamps[key]=stamp
        if key in self.cached_frames: return self.cached_frames[key]
        return self.feed.placeholder if self.feed else None

    def frame_status(self):
        if self.selected:
            return {key: dict(mode='历史快照', captured_at=self.selected.get('frames', {}).get(key, {}).get('captured_at'))
                    for key in ('gazebo', 'rviz')}
        out = {}
        for key in ('gazebo', 'rviz'):
            frame, stamp = self.feed.last_frame(key) if self.feed else (None, None)
            available = self.feed.available(key) if self.feed else False
            out[key] = dict(mode='实时' if available else '历史画面' if frame or key in self.cached_frames else '暂无画面',
                            captured_at=stamp if stamp is not None else self.cached_stamps.get(key))
        return out

    def work(self):
        while not self.closed.is_set():
            action, args = self.jobs.get()
            try:
                if action == 'connect': self.connect()
                elif action == 'launch':self.connect(allow_launch=True,world=args['world'])
                elif action == 'plan':self.plan_mission(args)
                elif action == 'navigation_plan':self.plan_navigation(args)
                elif action == 'navigation_prepare':self.prepare_navigation(args)
                elif action == 'show_viewers':self.show_viewers()
                elif action == 'start': self.run_task(args['targets'],resume_of=args.get('resume_of'),navigation=args.get('navigation'))
                elif action == 'reset': self.stop_provider(); self.connect(allow_launch=True,world=args['world'])
                elif action == 'stop_p1':self.stop_vehicle()
                elif action == 'close_p1': self.stop_provider()
                elif action == 'verify': self.verify_stop()
                elif action == 'exit':
                    self.detach(); self.phase = 'P2已退出 · P1保持待命'; self.closed.set()
            except Exception as error:
                with self.lock:
                    self.phase = '操作未完成'; self.error = str(error)
                    if action in ('navigation_plan','navigation_prepare'):
                        self.navigation=None;self.navigation_state='failed';self.selected=None
            finally:
                with self.lock: self.busy = self.task_running = False

    def connect(self, *, allow_launch=False, world=None, start_pose=None):
        if self.connected:
            if self.monitor and self.monitor.snapshot().get('usable'):
                self.phase = 'P1已连接 · 待命'; return
            # Rebuild only consumer channels; retain the owned provider identity.
            self.detach()
        info = self.info
        if info and info.get('ros_domain',146)!=self.ros_domain:
            raise ValueError('P1_ROS_DOMAIN_MISMATCH')
        if info:
            try:
                health = HttpTransport(info['url'], timeout_s=1).health()
                if health != info['identity']: raise ValueError('P1身份变化')
            except Exception:
                # A living but unreachable owned host must not be silently replaced.
                if self.owned_alive(info): raise ValueError('已有P1仍运行但不可连接；请先停止P1')
                info = None
        if info is None:
            if not allow_launch:raise ValueError('NO_EXISTING_P1_START_SIMULATION_EXPLICITLY')
            self.world=world or self.world
            directory = self.root / 'providers' / uuid4().hex
            directory.parent.mkdir(exist_ok=True)
            command = [sys.executable, '-m', 'feedback_agent.demo.provider', '--output', str(directory),'--world',self.world,
                       '--domain',str(self.ros_domain),'--controller',self.controller]
            if start_pose is not None:command+=['--spawn-pose',*[str(v) for v in start_pose]]
            if self.headless: command.append('--headless')
            elif self.rviz_config: command += ['--rviz-config', str(Path(self.rviz_config).resolve())]
            with (self.root / ('provider-' + directory.name + '.log')).open('x') as log:
                process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            # Record ownership immediately, including failed startup, so stop remains possible.
            info = dict(directory=str(directory), pid=process.pid, process_stamp=process_stamp(process.pid),ros_domain=self.ros_domain)
            self.info = info; save(self.root / 'provider.json', info)
            deadline = time.monotonic() + 90
            while time.monotonic() < deadline:
                ready = directory / 'provider-ready.json'
                if ready.exists(): info = json.loads(ready.read_text()); break
                if process.poll() is not None: raise ValueError('P1启动失败；查看provider日志')
                time.sleep(.1)
            else: raise ValueError('P1启动超时；请停止P1后检查日志')
        direct = HttpTransport(info['url'], timeout_s=1)
        if direct.health() != info['identity']: raise ValueError('P1身份不匹配')
        clients = open_transports(info['url'], info['identity'], ProcessTransport)
        try:
            directory = Path(info['directory'])
            inputs = json.loads((directory / 'inputs.json').read_text())
            profile = json.loads((directory / 'profile.json').read_text())
            if inputs.get('road_scene'):
                from ..planning.road_scene import verify_world
                checked=verify_world(inputs['road_scene'],Path(profile['runtime_dir'])/'world.sdf',float(profile['environment']['VEHICLE_STEP_SIZE']))
                if checked!=profile.get('road_scene'):raise ValueError('ROAD_SCENE_PROFILE_MISMATCH')
            reader = P1Adapter(clients[2], identity=info['identity'])
            monitor = ObservationMonitor(lambda: reader.observe(reader.episode_id), reader.run_id, reader.episode_id,
                                         on_sample=self.capture_plot_observation)
            monitor.start(); monitor.wait_initial(3)
            if not monitor.snapshot().get('usable'): raise ValueError('P1观测未就绪')
            view_directory = self.root / 'viewers' / uuid4().hex
            view_directory.mkdir(parents=True)
            feed = None if self.headless else WindowFeed(view_directory, profile['launch_id'],display=info.get('display'))
        except BaseException:
            if 'monitor' in locals(): monitor.close()
            for client in clients: client.close()
            raise
        self.info, self.inputs, self.config = info, inputs, profile['config']
        self.world=info.get('world','empty')
        self.controller=info.get('controller','baseline')
        self.clients, self.monitor, self.feed = clients, monitor, feed
        self.connected = True; self.phase = 'P1已连接 · 待命'
        save(self.root / 'provider.json', info)

    def owned_alive(self, info):
        try:
            directory = Path(info['directory']).resolve()
            if not directory.is_relative_to(self.root / 'providers'): return False
            args = Path('/proc', str(info['pid']), 'cmdline').read_bytes().split(b'\0')
            return (process_stamp(info['pid']) == info['process_stamp'] and
                    b'feedback_agent.demo.provider' in args and str(directory).encode() in args)
        except (OSError, KeyError, ValueError): return False

    def detach(self):
        self.frames()
        if self.feed: self.feed.close()
        self.feed = None
        if self.monitor: self.monitor.close()
        self.monitor = None
        for client in self.clients: client.close()
        self.clients = []; self.connected = False

    def stop_provider(self):
        info = self.info
        self.detach()
        if info and self.owned_alive(info):
            os.kill(info['pid'], signal.SIGTERM)
            deadline = time.monotonic() + 25
            while time.monotonic() < deadline and self.owned_alive(info): time.sleep(.1)
            if self.owned_alive(info): raise ValueError('P1未退出，不允许重置')
        if info:
            result_file = Path(info['directory']) / 'result.json'
            if not result_file.exists(): raise ValueError('P1退出证据缺失；保留实例记录')
            result = json.loads(result_file.read_text())
            if result.get('owned_cleanup', {}).get('remaining_pids') != []:
                raise ValueError('P1资源清理未核验，不允许重置')
        self.info = None; self.safe = True;self.planned=None;self.paused_ticket=None;self.navigation=None
        (self.root/'paused-task.json').unlink(missing_ok=True)
        (self.root / 'provider.json').unlink(missing_ok=True)
        (self.root / 'active-task.json').unlink(missing_ok=True)
        self.phase = 'P1已停止 · P2继续运行'

    def verify_stop(self):
        if (not self.connected or self.last_environment is None or not self.last_result
                or self.last_result.get('command_uncertain')):
            raise ValueError('无法在同一已知任务上核验；请停止P1后重置')
        checked = self.last_environment.stop_vehicle(uuid4().hex, self.last_environment.episode_id)
        checked['checked_at'] = datetime.now(timezone.utc).isoformat()
        save(self.store.directory(self.current_id) / ('stop-check-' + uuid4().hex + '.json'), checked)
        (self.store.directory(self.current_id) / 'report.html').write_text(self.store.report(self.current_id), encoding='utf-8')
        self.safe = checked.get('stop_verified') is True
        if self.safe:
            (self.root / 'active-task.json').unlink(missing_ok=True)
            self.phase = '后续停稳核验通过 · 原任务结果保留'
        else: raise ValueError('仍未确认停稳，禁止新运动')

    def publish(self, event):
        with self.lock:
            if not self.running_view: return
            if event['event'] == 'phase': self.phase = event['phase']
            if event['event'] == 'action_bound': self.running_view['action_id'] = event['action_id']
            segment=self.running_view.get('active_segment')
            if segment and event['event']=='action_bound':
                segment.update(action_id=event['action_id'],request_id=self.running_view.get('request_id'),status='executing')
                tracking_quality.bind(self.running_view)
            if segment and event['event']=='step_verified':
                segment['status']='verified';tracking_quality.verify(self.running_view)
            if event['event']=='result' and isinstance(event.get('result'),dict) and 'state' in event['result']:
                self.running_view['last_provider_action']=event['result']
            if event['event'] in ('passive_decision','execution_decision'):
                provider=self.running_view.get('last_provider_action',{})
                self.running_view['decisions'].append(dict(trigger=event.get('trigger'),
                    source=event.get('source','P1_action_feedback'),evidence=provider,
                    observation_id=(self.monitor.snapshot().get('observation') or {}).get('observation_id'),
                    selected=event.get('decision'),
                    options=[event.get('decision')],next_options_after_stop=['GENERATE_NEW_PLAN','END_TASK'],
                    reason='当前为确定性规则：仅核验完成后推进；动作提前结束或状态失效先停止核验，不从零速推断障碍。'))
            if event['event']=='path_plan':
                plan=event.get('plan',{})
                self.running_view['decisions'].append(dict(trigger='PATH_VALIDATION',source='known_static_map',
                    selected=(plan.get('avoidance') or {}).get('selected',plan.get('status')),reason=plan.get('reason'),
                    evidence=plan.get('avoidance'),point=event.get('point_id')))
            if event['event'] == 'intent' and event.get('tool') == 'navigate_to':
                self.running_view['request_id'] = event['request_id']
            if event['event'] in ('phase', 'action_bound', 'passive_decision', 'step_verified', 'cleanup'):
                self.running_view['events'].append(event)

    def capture_plot_observation(self, observation):
        """Called only for accepted new monitor samples; no I/O or control action."""
        with self.lock:
            view=self.running_view
            if (not self.task_running or not view or view['task_id']!=self.current_id or
                    (observation.get('run_id'),observation.get('episode_id'))!=
                    (view['identity']['run_id'],view['identity']['episode_id'])):return
            previous=view.get('last_plot_observation')
            if previous and observation['sim_time_s']<=previous['sim_time_s']:return
            state=observation['vehicle_state']
            view['trajectory'].append([state['x_m'],state['y_m']])
            view['trajectory']=view['trajectory'][-4000:]
            view['last_plot_observation']=deepcopy(observation)
            tracking_quality.sample(view,observation)

    def stop_vehicle(self):
        if not self.connected:raise ValueError('P1_NOT_CONNECTED')
        environment=self.last_environment
        if environment is None or environment.run_id!=self.info['identity']['run_id']:
            environment=P1Adapter(self.clients[0],identity=self.info['identity'],cleanup_transport=self.clients[1],
                stop_speed=self.config['stop_speed'],stop_dwell_s=self.config['dwell'],stop_timeout_s=3)
        checked=environment.stop_vehicle(uuid4().hex,environment.episode_id)
        save(self.root/('vehicle-stop-'+uuid4().hex+'.json'),checked)
        self.safe=checked.get('stop_verified') is True
        self.phase='VEHICLE_STOPPED_P1_RETAINED' if self.safe else 'STOP_UNVERIFIED'

    def plan_mission(self,args):
        observation=self.monitor.snapshot()['observation'];state=observation['vehicle_state']
        if state['speed_mps']>self.config['stop_speed']:raise ValueError('PLAN_REQUIRES_STOPPED_VEHICLE')
        start=[state[k] for k in ('x_m','y_m','yaw_rad')]
        registered=self.info.get('targets',{'A':TARGETS['A'],'B':TARGETS['B']})
        plan=candidates(self.inputs['map'],self.inputs['vehicle'],start,registered,args['targets'],
            optimize=args.get('optimize') is True,relay=args.get('relay') is True)
        plan.update(identity=self.info['identity'],observation_id=observation['observation_id'],world=self.world)
        plan['plan_id']=uuid4().hex
        plan['decisions']=[dict(trigger='KNOWN_STATIC_MAP_PLAN',source=self.world,
            selected='RECOMMEND' if row['id']==plan['recommended'] else 'FEASIBLE' if row['feasible'] else 'REJECT',
            order=row['order'],length_m=row['length_m'],reason=row['reason']) for row in plan['candidates']]
        self.planned=plan
        folder=self.root/'plans';folder.mkdir(exist_ok=True);save(folder/(uuid4().hex+'.json'),plan)
        self.phase='CANDIDATES_READY' if plan['recommended'] else 'NO_FEASIBLE_CANDIDATE_NO_MOTION'

    def show_viewers(self):
        if not self.connected or not self.info:raise ValueError('P1_NOT_CONNECTED')
        if self.headless:raise ValueError('GUI_DISABLED_HEADLESS')
        if HttpTransport(self.info['url'],timeout_s=2).health()!=self.info['identity']:
            raise ValueError('P1_IDENTITY_CHANGED')
        profile=json.loads((Path(self.info['directory'])/'profile.json').read_text(encoding='utf-8'))
        directory=self.root/'viewers'/('show-'+uuid4().hex);directory.mkdir(parents=True)
        from .background_display import display_environment
        result=subprocess.run([sys.executable,str(Path(__file__).with_name('window_capture.py')),
            '--output',str(directory),'--launch-id',profile['launch_id'],'--raise-once','--restore-missing',
            '--runtime-dir',profile['runtime_dir'],'--domain',str(profile['environment']['ROS_DOMAIN_ID'])],
            capture_output=True,text=True,timeout=20,
            env=display_environment(self.info['display']) if self.info.get('display') else None)
        (directory/'show.log').write_text(result.stdout+result.stderr,encoding='utf-8')
        if result.returncode:raise ValueError('当前实例窗口未找到或无法显示；P1未重启、车辆未复位。请检查窗口采集与客户端日志。')
        self.phase='OWNED_GAZEBO_RVIZ_SHOW_REQUESTED'

    def prepare_navigation(self,args):
        if args.get('scope','runtime')!='runtime':
            self.plan_navigation(args);return
        from .configuration import preflight,needs_reset
        if not self.safe:raise ValueError('STOP_UNVERIFIED')
        # A P2 restart must reconnect and inspect a living owned P1 before any
        # destructive preparation, rather than treating "not connected" as idle.
        if not self.connected and self.info and self.owned_alive(self.info):self.connect()
        sample=self.monitor.snapshot() if self.monitor else {}
        observation=sample.get('observation') if sample.get('usable') else None
        if self.connected and observation is None:raise ValueError('CURRENT_P1_STATE_UNKNOWN')
        if observation and abs(observation['vehicle_state']['speed_mps'])>self.config['stop_speed']:
            raise ValueError('CONFIGURATION_REQUIRES_STOPPED_VEHICLE')
        maps=Path(__file__).resolve().parents[2]/'examples/maps'
        vehicle=(self.inputs or {}).get('vehicle') or json.loads((maps/'preview-vehicle.json').read_text(encoding='utf-8'))
        spec=preflight(args,current_world=self.world,observation=observation,vehicle=vehicle)
        reason=needs_reset(spec,self.world,observation,self.connected,args.get('restart') is True)
        if spec['controller']!=self.controller:reason='CONTROLLER_CHANGED'
        folder=self.root/'configurations';folder.mkdir(exist_ok=True)
        record=dict(configuration_id=uuid4().hex,requested=deepcopy(args),resolved=spec,reset_reason=reason,
                    reset_performed=False,before_identity=deepcopy((self.info or {}).get('identity')),stage='preflight_passed')
        path=folder/(record['configuration_id']+'.json');save(path,record)
        try:
            if reason:
                self.phase='CONFIGURATION_PREPARING_P1'
                if self.info:self.stop_provider()
                self.controller=spec['controller']
                self.connect(allow_launch=True,world=spec['world'],start_pose=spec['start'])
                record['reset_performed']=True
            record.update(stage='P1_ready',after_identity=deepcopy(self.info['identity']))
            save(path,record);self.phase='CONFIGURATION_PLANNING'
            self.plan_navigation(dict(scope='runtime',start=spec['start'],goal=spec['goal'],selection=spec['selection'],
                                      use_current_start=True,configuration=record))
            record.update(stage='preview_ready',plan_id=self.navigation['plan_id'] if self.navigation else None)
        except Exception as error:
            record.update(stage='failed',error=str(error));raise
        finally:save(path,record)

    def plan_navigation(self,args):
        selection=navigation_options(args.get('selection'))
        scope=args.get('scope','runtime');start=args.get('start');goal=args.get('goal')
        if scope=='runtime':
            if not self.connected or not self.monitor or not self.monitor.snapshot().get('usable'):
                raise ValueError('P1_NOT_READY')
            if not self.safe:raise ValueError('STOP_UNVERIFIED')
            observation=self.monitor.snapshot()['observation']
            if observation['vehicle_state']['speed_mps']>self.config['stop_speed']:
                raise ValueError('PLAN_REQUIRES_STOPPED_VEHICLE')
            if args.get('use_current_start') is True:
                start=[observation['vehicle_state'][key] for key in ('x_m','y_m','yaw_rad')]
            road=self.inputs.get('road_scene')
            if road:
                from ..planning.road_scene import plan_road
                value=plan_road(road,self.inputs['vehicle'],start,goal,selection,approach=True)
            else:value=navigation_plan(self.inputs['map'],self.inputs['vehicle'],start,goal,selection)
            value.update(identity=self.info['identity'],scope=scope,world=self.world,
                         known_obstacles=self.inputs.get('known_obstacles',[]),
                         start_source='P1_observation' if args.get('use_current_start') is True else 'manual_preview',
                         start_observation_id=observation['observation_id'])
            value['desired_speed_mps']=min(self.config.get('max_speed',1.),.5)
            value['speed_policy']='2D low-speed verification scope: cap requested speed at 0.5m/s for every route'
            if road:
                value['desired_speed_mps']=.35 if road.get('obstacle_scenario') else .5
                value['speed_policy']='known static obstacle baseline: cap 0.35m/s, unchanged tracking gates' if road.get('obstacle_scenario') else 'same-source road baseline: 0.5m/s, stop and verify route checkpoints'
            if selection['local_planner']=='curvature_hybrid_astar':
                value['desired_speed_mps']=min(self.config.get('max_speed',1.),.5)
                value['speed_policy']='experimental curvature reference: cap 0.5m/s; current static engineering verification scope'
        elif scope=='karlsruhe':
            if selection['global_planner']=='clearance_astar':raise ValueError('CLEARANCE_ASTAR_REQUIRES_GRID_SCENE')
            directory=Path(__file__).resolve().parents[2]/'examples/maps'
            source=json.loads((directory/'karlsruhe.source.json').read_text(encoding='utf-8'))
            if hashlib.sha256((directory/'karlsruhe.osm').read_bytes()).hexdigest()!=source['sha256']:
                raise ValueError('CITY_MAP_HASH_MISMATCH')
            network=lanelet_network(directory/'karlsruhe.osm')
            if not isinstance(start,list) or len(start)!=3:raise ValueError('INVALID_START_POSE')
            result=road_route(network,start[:2],goal,algorithm=selection['global_planner'],edge_snap=True)
            value=dict(scope=scope,selection=selection,start_pose=start,goal_xy_m=goal,status=result['status'],
                       reason=result['reason'],global_plan=result,local_plan=None,source=source,
                       map_sha256=result['map_sha256'],network=network,
                       local_unavailable_reason='HD_LANE_GEOMETRY_AND_MATCHED_WORLD_REQUIRED',execution_authorized=False)
            if result['status']=='found':
                vehicle=(self.inputs['vehicle'] if self.inputs else
                         json.loads((directory/'preview-vehicle.json').read_text(encoding='utf-8')))
                preview=local_preview(network,result,vehicle,start[2],selection)
                value.update(local_plan=preview.get('local_plan'),local_preview=preview,
                             local_unavailable_reason='OFFLINE_PREVIEW_ONLY_WORLD_ALIGNMENT_REQUIRED')
        else:raise ValueError('UNKNOWN_MAP_SCOPE')
        value['plan_id']=uuid4().hex
        if args.get('configuration'):value['configuration']=deepcopy(args['configuration'])
        folder=self.root/'navigation';folder.mkdir(exist_ok=True);save(folder/(value['plan_id']+'.json'),value)
        with self.lock:
            self.navigation=value;self.navigation_state='ready';self.selected=None
            self.phase='NAVIGATION_PLAN_READY' if value['status']=='found' else 'NAVIGATION_NO_PATH_NO_MOTION'

    def run_task(self, points, resume_of=None, navigation=None):
        task_id=self.current_id;directory=self.store.directory(task_id);directory.mkdir()
        save(self.root/'active-task.json',dict(task_id=task_id,identity=self.info['identity']))
        cfg=self.config;identity=self.info['identity'];target=' -> '.join(points)
        targets=TARGETS if navigation is None else (navigation.get('segment_targets') or {p:navigation['goal_xy_m'] for p in points})
        save(directory/'context.json',dict(identity=identity,provider_directory=self.info['directory'],
            targets=points,resume_of=resume_of,config=cfg,map=self.inputs['map'],vehicle=self.inputs['vehicle'],
            p2_sources=self.source_manifest,selected_candidates=self.planned,navigation=navigation))
        self.running_view=dict(task_id=task_id,target=target,points=points,state='running',reason=None,
            identity=identity,events=[],decisions=[],reference=[],trajectory=[],resume_of=resume_of,
            world=self.world,known_obstacles=self.inputs.get('known_obstacles',[]),
            navigation_selection=None if navigation is None else navigation['selection'])
        self.running_view['navigation_plot']=navigation_plot(navigation,(self.inputs.get('road_scene') or {}).get('route_lanes',[]))
        environment=P1Adapter(self.clients[0],identity=identity,cleanup_transport=self.clients[1],
            stop_speed=cfg['stop_speed'],stop_dwell_s=cfg['dwell'],stop_timeout_s=3,
            desired_speed_mps=None if navigation is None else navigation.get('desired_speed_mps'))
        self.last_environment=environment;result=None;already=[]
        try:
            observed=environment.observe(environment.episode_id)
            if observed['validity']!='valid' or not self.monitor.snapshot().get('usable'):raise ValueError('INVALID_OBSERVATION')
            state=observed['vehicle_state'];remaining=list(points)
            while remaining and math.dist([state['x_m'],state['y_m']],targets[remaining[0]])<=cfg['position_tolerance'] and state['speed_mps']<=cfg['stop_speed']:
                already.append(remaining.pop(0))
            def prepare(point,observation):
                if self.cancelled.is_set():return dict(status='not_found',reason='PLAN_CANCELLED')
                state=observation['vehicle_state'];start=[state[k] for k in ('x_m','y_m','yaw_rad')]
                if navigation is None:
                    plan=search(self.inputs['map'],self.inputs['vehicle'],start,targets[point],seconds=2.)
                else:
                    road=self.inputs.get('road_scene')
                    if point==points[0] and not resume_of:
                        if (math.dist(start[:2],navigation['start_pose'][:2])>.05 or
                                abs(math.remainder(start[2]-navigation['start_pose'][2],2*math.pi))>.05):
                            raise ValueError('CONFIRMED_PLAN_START_CHANGED')
                        selected_plan=deepcopy(navigation)
                    elif road and navigation.get('obstacle_approach') and point==points[1]:
                        from .obstacle_observation import read_lidar,plan_after_obstacle
                        profile=json.loads((Path(self.info['directory'])/'profile.json').read_text())
                        if profile['run_id']!=identity['run_id']:
                            raise ValueError('OBSTACLE_OBSERVATION_IDENTITY_CHANGED')
                        scan=read_lidar(profile['runtime_dir'],profile['launch_id'],observation['sim_time_s'])
                        selected_plan=plan_after_obstacle(road,self.inputs['vehicle'],start,targets[point],navigation['selection'],scan)
                        with self.lock:
                            self.running_view['obstacle_decision']=deepcopy(selected_plan['obstacle_decision'])
                    elif road:
                        from ..planning.road_scene import plan_road
                        selected_plan=plan_road(road,self.inputs['vehicle'],start,targets[point],navigation['selection'])
                    else:selected_plan=navigation_plan(self.inputs['map'],self.inputs['vehicle'],start,targets[point],navigation['selection'])
                    plan=dict(selected_plan,poses=(selected_plan.get('local_plan') or {}).get('poses',[]))
                plan.update(point_id=point,start_observation_id=observation['observation_id'])
                with (directory/'segment-plans.jsonl').open('a') as stream:stream.write(json.dumps(plan)+'\n')
                if plan['status']=='found':
                    environment.references=ReferenceCatalog({point:[p[:2] for p in plan['poses']]})
                    with self.lock:
                        if self.current_id==task_id and self.running_view is not None:
                            self.running_view['reference'].extend(plan['poses'])
                            self.running_view['active_segment']=dict(point_id=point,index=points.index(point)+1,count=len(points),
                                reference=deepcopy(plan['poses']),status='prepared',action_id=None,request_id=None,
                                planned_path=deepcopy(plan['poses']),
                                start_observation_id=observation['observation_id'],start_sim_time_s=observation['sim_time_s'],
                                revision=digest(plan['poses']),avoidance=plan.get('avoidance'))
                return plan
            if remaining:
                with (directory/'trace.jsonl').open('x') as stream:
                    result=run_baseline(Task(task_id,tuple(remaining)),environment,
                        Budget(seconds=mission_seconds(navigation),steps=10000,calls=10,recoveries=0),
                        config=SupervisorConfig(io_timeout_s=3,cleanup_timeout_s=5,poll_interval_s=.05,
                            planning_timeout_s=8 if navigation and navigation.get('obstacle_approach') else 12 if navigation and navigation['selection']['global_planner']=='clearance_astar'
                            and navigation['selection']['local_planner'] in ('guided_hybrid_astar','curvature_hybrid_astar') else None),
                        cancelled=self.cancelled.is_set,state_snapshot=self.monitor.snapshot,
                        prepare_reference=prepare,journal=Journal(stream,self),recovery=False)
                result['verified']=already+result['verified']
            else:
                checked=environment.stop_vehicle(uuid4().hex,environment.episode_id)
                result=dict(state='completed',reason='ALREADY_AT_GOALS',verified=already,**checked)
        except Exception as error:
            try:stopped=environment.stop_vehicle(uuid4().hex,environment.episode_id).get('stop_verified') is True
            except Exception:stopped=False
            result=dict(state='not_started',reason=str(error),stop_verified=stopped,verified=already)
        finally:
            obstacle=(self.running_view or {}).get('obstacle_decision')
            if result.get('reason')=='PATH_NOT_FOUND' and obstacle:
                result.update(reason=obstacle['reason'],obstacle_decision=deepcopy(obstacle))
            self.safe=result.get('stop_verified') is True and not result.get('command_uncertain',False)
            verified=result.get('verified',[]);remaining=points[len(verified):]
            if self.pause_requested and remaining:
                self.paused_ticket=dict(task_id=task_id,remaining=remaining,identity=identity,navigation=navigation)
                save(self.root/'paused-task.json',self.paused_ticket)
                if self.safe:result.update(state='paused',reason='OPERATOR_PAUSE_STOP_VERIFIED')
            else:
                self.paused_ticket=None;(self.root/'paused-task.json').unlink(missing_ok=True)
            with self.lock:
                tracking_quality.finish(self.running_view,result['state'],result.get('stop_verified'))
                result['tracking_quality']=deepcopy(self.running_view['tracking_quality'])
            self.last_result=result;save(directory/'result.json',result)
            sample=self.monitor.snapshot()
            view=dict(self.running_view,state=result['state'],reason=result['reason'],
                primary_reason=result.get('primary_reason',result['reason']),verified=verified,remaining=remaining,
                stop_verified=result.get('stop_verified'),final_observation=sample.get('observation'),
                saved_at=datetime.now(timezone.utc).isoformat(),frames=self.frame_status())
            self.store.save(view,self.frames())
            if self.safe:(self.root/'active-task.json').unlink(missing_ok=True)
            with self.lock:
                self.display=view;self.running_view=None
                self.phase='TASK_PAUSED_P1_RETAINED' if self.paused_ticket and self.safe else 'TASK_ENDED_P1_READY' if self.safe else 'STOP_UNVERIFIED'

    def close(self):
        if not self.closed.is_set():self.command('exit')
        self.thread.join(15)
