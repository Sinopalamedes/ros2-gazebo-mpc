"""Read-only audit/export of public P2 transitions; not an RL training pipeline.

Only current vehicle scalars enter model_input. Future observations/results,
IDs, source names and injected-harness labels never enter those features.
Episode splitting prevents adjacent-frame leakage, not scenario/OOD leakage.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import time


TOOLS={'navigate_to':'motion-submission','request_replan':'recovery-action',
       'cancel_action':'stop-request','stop_vehicle':'stop-request','get_action':'supervision-poll',
       'observe':'supervision-poll','inspect_checkpoint':'verification','finish_task':'verification'}
STATES={'accepted','running','succeeded','failed','cancelled','timed_out','interrupted'}
REASONS={'NO_PROGRESS','EXECUTION_TIMEOUT','CANCEL_REQUESTED','STOP_REQUESTED','GOAL_VERIFIED',
         'STALE_OBSERVATION','SOLVER_FAILED','LEASE_EXPIRED','SESSION_FENCED','PROFILE_MISMATCH'}
ERRORS={'COMMAND_UNCERTAIN','P1_UNAVAILABLE','IO_TIMEOUT','TIME_LIMIT','CANCELLED','PROFILE_MISMATCH',
        'STALE_EPISODE','STALE_OBSERVATION','OBSERVATION_CONFLICT','ENVIRONMENT_ERROR',
        'P1_REQUEST_REJECTED','SESSION_REVOKED','SESSION_UNAVAILABLE','NO_PROGRESS','EXECUTION_TIMEOUT'}


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def finite(value):return type(value) in (int,float) and math.isfinite(value)


def identity(value):return isinstance(value,str) and 1<=len(value)<=128


def load_bytes(path):
    if path.stat().st_size>8388608:raise ValueError('INPUT_TOO_LARGE')
    data=path.read_bytes()
    if len(data)>8388608:raise ValueError('INPUT_TOO_LARGE')
    return data


def decode(data):
    def reject(value):raise ValueError('NONFINITE_JSON')
    try:return json.loads(data,parse_constant=reject)
    except RecursionError:raise ValueError('INVALID_JSON_DEPTH') from None


def observation(raw,run_id,episode_id):
    if raw is None:return None
    if not isinstance(raw,dict):raise ValueError('INVALID_OBSERVATION')
    if raw.get('run_id')!=run_id or raw.get('episode_id')!=episode_id:raise ValueError('OBSERVATION_IDENTITY_MISMATCH')
    if (raw.get('frame_id')!='world' or raw.get('contract_version')!='0.1'
            or not identity(raw.get('observation_id')) or not finite(raw.get('sim_time_s')) or raw['sim_time_s']<0):
        raise ValueError('INVALID_OBSERVATION')
    state=raw.get('vehicle_state')
    if not isinstance(state,dict) or any(not finite(state.get(k)) for k in ('x_m','y_m','yaw_rad','speed_mps')) or state['speed_mps']<0:
        raise ValueError('INVALID_VEHICLE_STATE')
    if raw.get('validity')!='valid':return None
    features=dict(x_m=state['x_m'],y_m=state['y_m'],yaw_sin=math.sin(state['yaw_rad']),
                  yaw_cos=math.cos(state['yaw_rad']),speed_mps=state['speed_mps'])
    signature=digest(dict(sim_time_s=raw['sim_time_s'],state={k:state[k] for k in ('x_m','y_m','yaw_rad','speed_mps')}))
    return dict(features=features,sim_time_s=raw['sim_time_s'],sample_id=raw['observation_id'],signature=signature)


def audit(run_directories):
    if not 1<=len(run_directories)<=8:raise ValueError('INVALID_SOURCE_COUNT')
    began=time.monotonic();candidates=[];sources=[];counts=Counter();seen={};obs_seen={};bad_episodes=set()
    last_time={};episode_backends={};episode_results={};events=0
    for directory in map(Path,run_directories):
        profile_bytes=load_bytes(directory/'profile.json');profile=decode(profile_bytes)
        if not isinstance(profile,dict):raise ValueError('INVALID_PROFILE')
        run_id,episode_id=profile.get('run_id'),profile.get('episode_id')
        if not identity(run_id) or not identity(episode_id):raise ValueError('INVALID_PROFILE_IDENTITY')
        backend=profile.get('backend')
        if not isinstance(backend,str) or backend not in ('p1-mathematical','gazebo_odometry_publisher','script'):raise ValueError('UNKNOWN_BACKEND')
        episode=(run_id,episode_id);group=digest(list(episode))
        if episode in episode_backends and episode_backends[episode]!=backend:bad_episodes.add(episode)
        episode_backends[episode]=backend
        trace=load_bytes(directory/'trace.jsonl');trace_sha=hashlib.sha256(trace).hexdigest()
        final=None
        if (directory/'result.json').exists():
            final_document=decode(load_bytes(directory/'result.json'))
            if not isinstance(final_document,dict):raise ValueError('INVALID_RESULT_DOCUMENT')
            value=final_document.get('state')
            if value in ('completed','failed','cancelled','budget_exhausted','command_uncertain','not_started'):final=value
        if final is not None:
            if episode in episode_results and episode_results[episode]!=final:
                bad_episodes.add(episode);counts['conflicting_episode_result']+=1
            episode_results[episode]=final
        sources.append(dict(trace_sha256=trace_sha,profile_sha256=hashlib.sha256(profile_bytes).hexdigest(),
                            run_id=run_id,episode_id=episode_id,backend=backend,episode_result=final))
        lines=trace.splitlines(keepends=True)
        for line_number,line in enumerate(lines,1):
            events+=1
            if events>100000 or time.monotonic()-began>10:raise ValueError('AUDIT_BUDGET_EXCEEDED')
            try:event=decode(line)
            except (ValueError,UnicodeError):
                counts['truncated_tail' if line_number==len(lines) and not line.endswith(b'\n') else 'invalid_json_line']+=1
                continue
            if not isinstance(event,dict) or event.get('event')!='transition':continue
            t=event.get('transition');counts['transitions_seen']+=1
            try:
                if (not isinstance(t,dict) or t.get('schema_version')!='p2-transition-0.1'
                        or t.get('run_id')!=run_id or t.get('episode_id')!=episode_id
                        or not identity(t.get('request_id')) or t.get('tool') not in TOOLS):
                    raise ValueError('INVALID_TRANSITION_IDENTITY')
                key=(run_id,episode_id,t['request_id']);sha=digest(t)
                if key in seen:
                    if seen[key]!=sha:
                        bad_episodes.add(episode);counts['conflicting_transition']+=1
                    else:counts['duplicate_transition']+=1
                    continue
                seen[key]=sha
                before=observation(t.get('observation_before'),run_id,episode_id)
                after=observation(t.get('observation_after'),run_id,episode_id)
                if before is None:raise ValueError('MISSING_VALID_BEFORE')
                for o in (before,after):
                    if o is None:continue
                    k=episode+(o['sample_id'],)
                    if k in obs_seen and obs_seen[k]!=o['signature']:
                        bad_episodes.add(episode);counts['conflicting_observation']+=1
                    obs_seen[k]=o['signature']
                if before['sim_time_s']<last_time.get(episode,0.):
                    bad_episodes.add(episode);raise ValueError('TIME_ROLLBACK')
                if after and after['sim_time_s']<before['sim_time_s']:
                    bad_episodes.add(episode);raise ValueError('TIME_ROLLBACK')
                last_time[episode]=(after or before)['sim_time_s']
                delta=after['sim_time_s']-before['sim_time_s'] if after else None
                duration_ok=(t.get('duration_sim_s') is None or delta is None
                             or finite(t['duration_sim_s']) and abs(t['duration_sim_s']-delta)<1e-6)
                if not duration_ok:counts['duration_mismatch']+=1
                result=t.get('result') if t.get('result_status')=='observed' and isinstance(t.get('result'),dict) else None
                outcome=dict(status='observed' if result is not None else 'unknown',
                    action_state=result.get('state') if result and result.get('state') in STATES else None,
                    reason_code=result.get('reason_code') if result and result.get('reason_code') in REASONS else None,
                    goal_verified=result.get('goal_verified') if result and type(result.get('goal_verified')) is bool else None,
                    after_features=None if after is None else after['features'],duration_sim_s=delta,
                    error_code=t.get('error_code') if t.get('error_code') in ERRORS else None)
                advancing=after is not None and delta>0 and result is not None and duration_ok
                if after and before['sample_id']==after['sample_id']:counts['repeated_observation_pair']+=1
                if result is None:counts['unknown_outcome']+=1
                role=TOOLS[t['tool']]
                split_value=int(group[:8],16)%100
                split='train' if split_value<70 else 'validation' if split_value<85 else 'test'
                row=dict(schema_version='p2-audited-transition-0.1',
                    metadata=dict(sample_id=digest(list(key)),run_id=run_id,episode_id=episode_id,
                                  split_group=group,split=split,backend=backend,trace_sha256=trace_sha,line=line_number),
                    model_input=before['features'],action=dict(tool=t['tool'],role=role),outcome=outcome,
                    eligibility=dict(observation_pair=advancing,policy_training=False,
                                     reason='task/goal/path not joined; controlled action alternatives not established'))
                row['metadata'].update({k:t.get(k) if identity(t.get(k)) else None
                                        for k in ('task_id','step_id','request_id','action_id','point_id')})
                candidates.append((episode,row))
                if len(candidates)>10000:raise ValueError('AUDIT_BUDGET_EXCEEDED')
            except (ValueError,TypeError,KeyError,OverflowError) as error:
                if str(error)=='AUDIT_BUDGET_EXCEEDED':raise
                # Only fixed codes, never arbitrary input/error strings.
                code=str(error) if str(error) in {'INVALID_TRANSITION_IDENTITY','MISSING_VALID_BEFORE','TIME_ROLLBACK',
                    'INVALID_OBSERVATION','OBSERVATION_IDENTITY_MISMATCH','INVALID_VEHICLE_STATE'} else 'INVALID_TRANSITION'
                counts['rejected_'+code]+=1
    rows=[row for episode,row in candidates if episode not in bad_episodes]
    counts['excluded_conflicting_episode_rows']=len(candidates)-len(rows)
    roles=Counter(row['action']['role'] for row in rows)
    backends=Counter(row['metadata']['backend'] for row in rows)
    groups={row['metadata']['split_group'] for row in rows}
    split_groups={name:sorted({row['metadata']['split_group'] for row in rows if row['metadata']['split']==name})
                  for name in ('train','validation','test')}
    blockers=['TASK_GOAL_PATH_NOT_JOINED','CONTROLLED_OUTCOME_COMPARISON_NOT_ESTABLISHED','SCENARIO_HOLDOUT_NOT_DEFINED']
    recovery_tools={row['action']['tool'] for row in rows if row['action']['role'] in ('recovery-action','stop-request')}
    if len(recovery_tools)<2:blockers.append('INSUFFICIENT_RECOVERY_ACTION_ALTERNATIVES')
    if len(groups)<2 or not split_groups['train'] or not (split_groups['validation'] or split_groups['test']):
        blockers.append('NO_HELD_OUT_EPISODES')
    if not any(row['eligibility']['observation_pair'] for row in rows):blockers.append('NO_TIME_ADVANCING_OBSERVATION_PAIRS')
    manifest=dict(schema_version='p2-transition-audit-0.1',sources=sources,rows=len(rows),counts=dict(counts),
        roles=dict(roles),backends=dict(backends),episodes=len(groups),split_groups=split_groups,
        split_scope='whole run+episode; not scenario/OOD validation',model_input_keys=['x_m','y_m','yaw_sin','yaw_cos','speed_mps'],
        model_input_excludes=['future state','outcome','IDs','backend','source filename','fault truth','scores'],
        runtime_freshness='not re-proven offline; source validity and identity/time consistency checked',
        source_authenticity='file hashes identify supplied bytes; not cryptographic origin or physical plausibility certification',
        budget_scope='checked between input records; does not interrupt OS filesystem reads',
        elapsed_s=time.monotonic()-began,training_performed=False,model_artifact=None,
        training_ready=False,blockers=blockers,scope='necessary data audit only; no reward inference or policy/dynamics certification')
    return rows,manifest


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir',action='append',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    if args.output.exists():parser.error('OUTPUT_EXISTS')
    try:
        rows,manifest=audit(args.run_dir)
        args.output.mkdir(parents=True,exist_ok=False)
        (args.output/'transitions.jsonl').write_text(''.join(json.dumps(row,ensure_ascii=False,allow_nan=False)+'\n' for row in rows),encoding='utf-8')
        (args.output/'audit.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    except (OSError,ValueError) as error:parser.error(str(error))
    print(json.dumps(dict(rows=manifest['rows'],episodes=manifest['episodes'],training_ready=False,blockers=manifest['blockers']),ensure_ascii=False))
    return 0


if __name__=='__main__':raise SystemExit(main())
