"""Independent audit of a complete, effective 24-task transport comparison."""
import json
from pathlib import Path
from audit_control_run import analyze,distribution
from model_identity import description_identity

root=Path(__file__).resolve().parents[1];out=root/'reports/transport-confirm-20261026'
if (out/'summary.json').exists():raise SystemExit('Refusing to overwrite transport confirmation')
observed=json.loads((out/'actual-transport.json').read_text());assert observed['passed']
groups={};fingerprints={}
for mode in ('inherit','UDPv4'):
    base=root/f'reports/transport-confirm-{mode}-20261026';plan=json.loads((base/'plan.json').read_text())
    tasks=[];timing=[];checks=[]
    for batch in (1,2,3):
        saved=json.loads((base/f'batch-{batch:02}/summary.json').read_text())
        assert saved['completed'] and saved['source_unchanged'] and saved['trace_complete'] and saved['transport_configuration_valid']
        for task in saved['results']:
            run=root/task['run_dir'];manifest=json.loads((run/'manifest.json').read_text());runtime=Path(manifest['runtime_dir'])
            audit=analyze(run);rows=[json.loads(s) for s in (run/'trajectory.jsonl').read_text().splitlines()]
            timing.extend(r['diagnostic']['control_round_trip_s'] for r in rows if 'control_round_trip_s' in r['diagnostic'])
            key=task['profile']+'-'+task['target']
            model=description_identity(runtime/'vehicle.urdf')
            assert model['raw_sha256']==manifest['robot_description_sha256'],'Raw model artifact changed'
            fingerprint=dict(source=manifest['source_sha256'],config=manifest['config'],path=manifest['reference_paths'],
                             xacro=manifest['xacro_sha256'],description_structure=model['structure_sha256'])
            if key in fingerprints:assert fingerprints[key]==fingerprint,'Unmatched comparison inputs'
            else:fingerprints[key]=fingerprint
            tests=dict(execution=task['exit_code']==0,stopped=audit['stop_verified'],
                quality=audit['lateral_rms_m']<=.06 and audit['lateral_max_m']<=.15,
                metrics=audit['online_offline_max_delta_m']<1e-10,
                timing=task['max_round_trip_s']<.08,configuration=task['transport_configuration_valid'],
                cleanup=not json.loads((runtime/'cleanup.json').read_text())['remaining_pids'])
            checks.append(dict(profile=task['profile'],target=task['target'],run_dir=task['run_dir'],tests=tests,passed=all(tests.values())))
            tasks.append(task)
    groups[mode]=dict(tasks=len(tasks),succeeded=sum(t['exit_code']==0 for t in tasks),checks=checks,
                      passed=all(c['passed'] for c in checks),round_trip=distribution(timing),
                      failures=[r for t in tasks for r in t['failures']])
result=dict(completed=True,effective_transport_verified=True,groups=groups,passed=all(g['passed'] for g in groups.values()),
    conclusion='Finite matched nominal-route comparison; absence of failures does not establish the historical jitter root cause or justify changing defaults alone.')
(out/'summary.json').write_text(json.dumps(result,indent=2))
lines=['# Effective transport comparison','',f"Matched 24-task checks passed: {result['passed']}. Runtime transport conditions verified.",'',
       '| Mode | Successful tasks | Round-trip P95 ms | Max ms |','|---|---:|---:|---:|']
for mode,g in groups.items():lines.append(f"| {mode} | {g['succeeded']}/12 | {g['round_trip']['p95_s']*1000:.3f} | {g['round_trip']['max_s']*1000:.3f} |")
lines+=['','Historical failures remain open under ISSUE-029. See frozen sources and per-run original traces.']
(out/'review.md').write_text('\n'.join(lines)+'\n')
print(json.dumps({mode:{k:v for k,v in g.items() if k not in ('checks','failures')} for mode,g in groups.items()}))
