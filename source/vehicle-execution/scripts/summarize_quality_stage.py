"""Independent final-source gate and evidence index for the 2026-10-26 iteration."""
import hashlib
import json
import math
from pathlib import Path
import sys

from audit_control_run import analyze, distribution

root = Path(__file__).resolve().parents[1]
destination = root/'reports/control-quality-20261026-final'
profile = json.loads((root/'configs/quality-profile.json').read_text())
digest = hashlib.sha256()
package = root/'src/vehicle_execution'
for path in sorted(package.rglob('*.py')):
    digest.update(path.relative_to(package).as_posix().encode())
    digest.update(path.read_bytes())
source_hash = digest.hexdigest()
xacro_hash = hashlib.sha256((root/'description/vehicle.urdf.xacro').read_bytes()).hexdigest()
checks, audits, normal_timings = [], [], {'baseline':{},'qp':{}}
folders = ['baseline-final','qp-final','baseline-repeat','qp-repeat']
expected = dict(normal_A=('succeeded','GOAL_VERIFIED'),normal_B=('succeeded','GOAL_VERIFIED'),
                normal_C=('succeeded','GOAL_VERIFIED'),cancel=('cancelled','CANCEL_REQUESTED'),
                timeout=('timed_out','EXECUTION_TIMEOUT'),blocked=('failed','NO_PROGRESS'),
                no_progress=('failed','NO_PROGRESS'),invalid_observation=('failed','STALE_OBSERVATION'),
                solver_failed=('failed','SOLVER_FAILED'))
for folder in folders:
    matrix = json.loads((root/'reports'/('control-quality-20261026-'+folder)/'matrix.json').read_text())
    for item in matrix:
        directory=root/item['run_dir']
        audit=analyze(directory)
        manifest=json.loads((directory/'manifest.json').read_text())
        runtime=Path(manifest['runtime_dir'])
        if not runtime.exists() and manifest['runtime_dir'].startswith('/mnt/d/'):
            runtime=Path('D:/'+manifest['runtime_dir'][7:])
        cleanup=json.loads((runtime/'cleanup.json').read_text())
        rows=[json.loads(s) for s in (directory/'trajectory.jsonl').read_text().splitlines()]
        cfg=manifest['config']
        bounded=True
        previous=0.0
        for row in rows:
            control=row['control']
            bounded &= (abs(control['acceleration_mps2'])<=cfg['max_accel']+1e-8 and
                        abs(control['steer_rad'])<=cfg['max_steer']+1e-8 and
                        abs(control['steer_rad']-previous)<=cfg['steer_rate']*cfg['dt']+1e-8)
            previous=control['steer_rad']
        check=dict(group=folder,case=item['case'],run_dir=item['run_dir'],
                   execution_passed=(item['exit_code']==0 and (audit['status']['state'],audit['status']['reason_code'])==expected[item['case']] and audit['stop_verified']),
                   metric_consistent=audit['online_offline_max_delta_m']<1e-10,
                   final_source=manifest['source_sha256']==source_hash,
                   final_model=manifest['xacro_sha256']==xacro_hash,
                   control_bounds=bounded, cleaned=not cleanup['remaining_pids'])
        if item['case'].startswith('normal'):
            check['tracking_passed']=(audit['lateral_rms_m']<=profile['normal']['lateral_rms_m'] and audit['lateral_max_m']<=profile['normal']['lateral_max_m'])
            check['timing_passed']=audit['timing']['control_round_trip_s']['max_s']<=profile['timing']['round_trip_s']
            goal=manifest['reference_paths'][0][-1]
            state=rows[-1]['observation']['vehicle_state']
            check['arrival_passed']=math.hypot(state['x_m']-goal[0],state['y_m']-goal[1])<=cfg['position_tolerance'] and state['speed_mps']<=cfg['stop_speed']
            for row in rows:
                for key,value in row['diagnostic'].items():
                    if key in audit['timing']:
                        normal_timings[audit['controller']].setdefault(key,[]).append(value)
        checks.append(check)
        audits.append(audit)
jobs=json.loads((destination/'jobs.json').read_text())
extra=json.loads((root/'reports/control-quality-20261026-extra/checks.json').read_text())
confirmation=json.loads((root/'reports/control-quality-20261026-scheduled/checks.json').read_text())
absolute_checks=[]
for name in ['scheduled','extra']:
    records=json.loads((root/f'reports/control-quality-20261026-{name}/results.json').read_text())
    for r in records:
        if r['backend']!='qp':
            continue
        magnitude=max(abs(r['initial_state']['y_m']),abs(r['disturbance'][1]) if r['disturbance'] else 0)
        absolute_checks.append(dict(case=r['case'],rms_m=r['rms_m'],nominal_offset_m=magnitude,
                                    in_absolute_scope=magnitude<=profile['recovery_absolute_scope_m'],
                                    passed=(magnitude>profile['recovery_absolute_scope_m'] or r['rms_m']<=profile['recovery']['lateral_rms_m'])))
physical=json.loads((root/'reports/control-quality-20261026-physical-repeat/comparison.json').read_text())
integration=json.loads((root/'reports/control-quality-20261026-integration/summary.json').read_text())
integration_audits=[analyze(root/r['run_dir']) for r in integration]
irregular=integration_audits[0]
irregular_quality=(irregular['lateral_rms_m']<=profile['irregular_qp']['lateral_rms_m'] and
                   irregular['lateral_max_m']<=profile['irregular_qp']['lateral_max_m'] and irregular['online_offline_max_delta_m']<1e-10)
timing=json.loads((root/'reports/control-quality-20261026-timing-final/results.json').read_text())
http=json.loads((root/'reports/control-quality-20261026-api/report.json').read_text())
passed=(all(all(v for k,v in c.items() if k not in ('group','case','run_dir')) for c in checks)
        and all(j['exit_code']==0 for j in jobs) and all(r['passed'] for r in extra)
        and all(r['passed'] for r in confirmation)
        and all(r['passed'] for r in absolute_checks)
        and physical['passed'] and irregular_quality and all(r['passed'] for r in integration) and all(r['passed'] for r in timing) and http['passed'])
summary=dict(passed=passed,source_sha256=source_hash,xacro_sha256=xacro_hash,profile=profile,
             matrix_checks=checks,jobs=jobs,timing={backend:{field:distribution(values) for field,values in fields.items()} for backend,fields in normal_timings.items()},
             extra_confirmation=extra,recovery_confirmation=confirmation,recovery_absolute_checks=absolute_checks,physical_repeat=physical,api_calls=len(http['checks']),
             timing_probe_passed=all(r['passed'] for r in timing),
             irregular_quality_passed=irregular_quality,integration_audits=integration_audits,
             known_limits=['Original finite-candidate controller fails the new offset tracking-quality gate, although it reaches the goal.',
                           '0.3/0.35m offsets improve relatively but do not meet the small-offset absolute RMS gate.',
                           'Effective steering-response fit is not measured joint feedback or physical identification.',
                           'Finite local repetitions do not guarantee hard real-time or real-vehicle reliability.'])
(destination/'summary.json').write_text(json.dumps(summary,indent=2))
(destination/'audits.json').write_text(json.dumps(audits,indent=2))
lines=['# Control-quality iteration review','',f'Final-source checks passed: **{passed}**',
       f'Source: `{source_hash}`',f'Xacro: `{xacro_hash}`','',
       '| Group | Case | Execution | Tracking | Timing | Metric agreement | Cleanup |',
       '|---|---|---|---|---|---|---|']
for c in checks:lines.append('| '+' | '.join(str(c.get(k,'n/a')) for k in ['group','case','execution_passed','tracking_passed','timing_passed','metric_consistent','cleaned'])+' |')
lines+=['','## Normal-run timing','', '| Backend | Field | Samples | P95 ms | Max ms |','|---|---|---:|---:|---:|']
for backend,fields in summary['timing'].items():
    for key,data in fields.items():
        lines.append(f"| {backend} | {key} | {data['samples']} | {data['p95_s']*1000:.3f} | {data['max_s']*1000:.3f} |")
lines+=['','## Remaining boundaries','']+['- '+s for s in summary['known_limits']]
(destination/'review.md').write_text('\n'.join(lines)+'\n')
print(json.dumps(dict(passed=passed,matrix_cases=len(checks),api_calls=summary['api_calls'])))
raise SystemExit(0 if passed else 1)
