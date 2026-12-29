"""Incremental read-only P2 observation metrics, separate from action outcome.

Not equivalent to P1's full control-tick report and never authorizes motion,
declares a stop, or changes a task terminal state.
"""
import math
from ..planning.geometry import finite,digest
from ..planning.search import guide_distance

LIMITS=dict(rms_m=.05,max_m=.1)


def _refresh(view):
    stats=view.get('_quality_stats') or {};rows=list(stats.get('actions',{}).values())
    count=sum(r['samples'] for r in rows);squared=sum(r['sum_squared'] for r in rows)
    rms=math.sqrt(squared/count) if count else None
    maximum=max((r['max_m'] for r in rows if r['samples']),default=None)
    exceeded=count>0 and (rms>LIMITS['rms_m'] or maximum>LIMITS['max_m'])
    status='unavailable' if not count else 'exceeded' if exceeded else 'collecting'
    if stats.get('finished') and count:
        status=('incomplete' if stats.get('state')!='completed' or not stats.get('stop_verified') else
                'insufficient' if stats.get('invalid_binding') or any(r['samples']<3 or r['gap'] or not r['verified'] for r in rows) else
                'failed' if exceeded else 'passed')
    view['tracking_quality']=dict(status=status,samples=count,rms_m=rms,max_m=maximum,segments=len(rows),
        limits=dict(LIMITS),observed_limit_exceeded=bool(exceeded),
        source='P2 accepted world/rear_axle observations vs action-bound reference',
        control_report_equivalent=False,max_allowed_sample_gap_s=.5,
        references=[dict(action_id=r['action_id'],revision=r['revision'],samples=r['samples'],gap=r['gap']) for r in rows])


def bind(view):
    segment=view.get('active_segment') or {};reference=segment.get('reference') or [];action=segment.get('action_id')
    stats=view.setdefault('_quality_stats',dict(actions={},finished=False))
    if stats['finished']:return False
    identity=view.get('identity') or {}
    if (not all(isinstance(identity.get(k),str) and identity[k] for k in ('run_id','episode_id')) or
            not isinstance(action,str) or not 2<=len(reference)<=2048 or
            any(not isinstance(p,(list,tuple)) or len(p)<2 or any(not finite(v) or abs(v)>1e6 for v in p[:2]) for p in reference)):
        stats['invalid_binding']=True;_refresh(view);return False
    revision=segment.get('revision') or digest(reference);segment['revision']=revision
    previous=stats['actions'].get(action)
    if previous:
        if previous['revision']!=revision:stats['invalid_binding']=True
        _refresh(view);return previous['revision']==revision
    times=[t for t in (segment.get('start_sim_time_s'),(view.get('last_plot_observation') or {}).get('sim_time_s')) if finite(t)]
    stats['actions'][action]=dict(action_id=action,revision=revision,samples=0,sum_squared=0.,max_m=0.,bound_sim=max(times) if times else None,
        last_sim=None,last_id=None,gap=False,verified=False)
    _refresh(view);return True


def sample(view,observation):
    stats=view.get('_quality_stats') or {};segment=view.get('active_segment') or {}
    row=stats.get('actions',{}).get(segment.get('action_id'));identity=view.get('identity') or {}
    if (stats.get('finished') or not row or segment.get('status')!='executing' or
            row['revision']!=segment.get('revision') or observation.get('validity')!='valid' or observation.get('frame_id')!='world' or
            (observation.get('run_id'),observation.get('episode_id'))!=(identity.get('run_id'),identity.get('episode_id'))):return False
    time=observation.get('sim_time_s');state=observation.get('vehicle_state') or {};point=[state.get('x_m'),state.get('y_m')]
    identifier=observation.get('observation_id')
    if (not finite(time) or time<0 or any(not finite(v) or abs(v)>1e6 for v in point) or not isinstance(identifier,str) or
            row['bound_sim'] is not None and time<row['bound_sim'] or
            row['last_sim'] is not None and (time<=row['last_sim'] or identifier==row['last_id'])):return False
    error=guide_distance(point,segment['reference'])
    if not finite(error):return False
    previous=row['last_sim'] if row['last_sim'] is not None else row['bound_sim']
    if previous is not None and time-previous>.5+1e-9:row['gap']=True
    row.update(samples=row['samples']+1,sum_squared=row['sum_squared']+error*error,
               max_m=max(row['max_m'],error),last_sim=time,last_id=identifier)
    _refresh(view);return True


def verify(view):
    segment=view.get('active_segment') or {};row=(view.get('_quality_stats') or {}).get('actions',{}).get(segment.get('action_id'))
    if row:row['verified']=True
    _refresh(view)


def finish(view,state,stop_verified):
    stats=view.setdefault('_quality_stats',dict(actions={}))
    stats.update(finished=True,state=state,stop_verified=stop_verified is True);_refresh(view)
