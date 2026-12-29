"""Audit fixed publication experiment, preserving negative and inconclusive findings."""
import hashlib
import json
from pathlib import Path
import statistics
import zipfile

root=Path(__file__).resolve().parents[1]
out=root/'reports/publication-trace-20261026'
if (out/'summary.json').exists():raise SystemExit('Refusing to overwrite experiment summary')
groups={}
sources=set()
for mode in ('synchronous','asynchronous'):
    directory=root/'reports'/('publication-'+mode+'-20261026')
    plan=json.loads((directory/'plan.json').read_text());sources.add(plan['source_sha256'])
    assert plan['batches']==2 and plan['publication']==mode
    tasks=[];events=[];runtimes=[]
    for batch in (1,2):
        summary=json.loads((directory/f'batch-{batch:02}'/'summary.json').read_text())
        assert summary['completed'] and summary['source_unchanged'] and summary['trace_complete']
        for task in summary['results']:
            run=root/task['run_dir'];manifest=json.loads((run/'manifest.json').read_text())
            assert manifest['source_sha256']==plan['source_sha256']
            runtime=Path(manifest['runtime_dir']);runtimes.append(runtime)
            identity=json.loads((runtime/'mpc-runtime.json').read_text())
            assert identity['rmw']=='rmw_fastrtps_cpp' and identity['publication_mode']==mode.upper()
            assert identity['xml_qos_override']!='1'
            events.extend(json.loads(s) for s in (runtime/'mpc-request-trace.jsonl').read_text().splitlines())
            tasks.append(task)
    replies=[e for e in events if e['event']=='reply_published']
    def stats(field):
        values=sorted(e[field] for e in replies)
        return dict(samples=len(values),median_s=statistics.median(values),
                    p95_s=values[int((len(values)-1)*.95)],max_s=max(values))
    groups[mode]=dict(tasks=len(tasks),succeeded=sum(t['exit_code']==0 for t in tasks),
        all_stop_verified=all(t['stop_verified'] for t in tasks),
        max_round_trip_s=max(t['max_round_trip_s'] for t in tasks),
        encode=stats('encode_wall_s'),publish_wall=stats('publish_wall_s'),
        publish_thread_cpu=stats('publish_thread_cpu_s'),publish_process_cpu=stats('publish_process_cpu_s'),
        runtime_dirs=[str(p) for p in runtimes])
assert len(sources)==1
h=hashlib.sha256();package=root/'src/vehicle_execution'
for file in sorted(package.rglob('*.py')):
    h.update(file.relative_to(package).as_posix().encode());h.update(file.read_bytes())
assert h.hexdigest()==next(iter(sources)),'Do not archive changed source as experiment source'
with zipfile.ZipFile(out/'frozen-source.zip','x',zipfile.ZIP_DEFLATED) as archive:
    for file in sorted(package.rglob('*.py')):archive.write(file,file.relative_to(root))
    for name in ('run_gazebo.sh','request_trace_soak.py','analyze_request_trace.py','summarize_publication_trace.py'):
        archive.write(root/'scripts'/name,'scripts/'+name)
result=dict(source_sha256=h.hexdigest(),groups=groups,
    all_tasks_succeeded=all(g['succeeded']==8 for g in groups.values()),
    all_stop_verified=all(g['all_stop_verified'] for g in groups.values()),
    interpretation='Fixed 16-task observation; no causal/root-cause or hard-real-time claim. Default remains inherit; no budget or QoS reliability change.')
(out/'summary.json').write_text(json.dumps(result,indent=2))
lines=['# Publication timing experiment','',
       'Fixed synchronous/asynchronous comparison; 2 batches each, 4 tasks per batch.',
       'All failures are retained. Results do not establish a rare-event root cause.','',
       '| Mode | Succeeded | Max round trip (ms) | Max publish call (ms) |',
       '|---|---:|---:|---:|']
for mode,g in groups.items():lines.append(f"| {mode} | {g['succeeded']}/8 | {g['max_round_trip_s']*1000:.3f} | {g['publish_wall']['max_s']*1000:.3f} |")
lines+=['','Default remains inherit. Preserve ISSUE-029 as unresolved. See summary.json and per-batch timelines for CPU/wall evidence.']
(out/'review.md').write_text('\n'.join(lines)+'\n')
print(json.dumps(result,indent=2))
