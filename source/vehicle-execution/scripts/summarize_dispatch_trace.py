"""Correlate fixed diagnostic failures with sampled scheduling counters, not root-cause guesses."""
import json
from pathlib import Path

root=Path(__file__).resolve().parents[1];base=root/'reports/dispatch-trace-20261026'
if (base/'summary.json').exists():raise SystemExit('Refusing to overwrite dispatch summary')
plan=json.loads((base/'plan.json').read_text());tasks=[];failures=[];samples=0;process_samples=0;errors=0
for batch in range(1,6):
    directory=base/f'batch-{batch:02}';result=json.loads((directory/'summary.json').read_text())
    assert result['completed'] and result['source_unchanged'] and result['trace_complete']
    assert json.loads((directory/'resource-summary.json').read_text())['dropped']==0
    rows=[json.loads(s) for s in (directory/'resources.jsonl').read_text().splitlines()]
    samples+=len(rows);process_samples+=sum('mpc_main_thread' in r for r in rows)
    errors+=sum('sample_error' in r.get('mpc_main_thread',{}) for r in rows)
    tasks+=result['results']
    for task in result['results']:
        for failure in task['failures']:
            received=next((e for e in failure['server_events'] if e['event']=='received'),None)
            if not received:continue
            start=received['sent_monotonic_s'];end=received['callback_entered_monotonic_s']
            valid=[r for r in rows if 'cpu_runtime_ns' in r.get('mpc_main_thread',{})]
            before=[r for r in valid if r['monotonic_s']<=start]
            after=[r for r in valid if r['monotonic_s']>=end]
            details=dict(batch=batch,run_dir=task['run_dir'],failure=failure)
            if before and after:
                first,last=before[-1],after[0];a,b=first['mpc_main_thread'],last['mpc_main_thread']
                if a['pid']==b['pid']:
                    details['sampled_bracket']=dict(pid=a['pid'],start_monotonic_s=first['monotonic_s'],end_monotonic_s=last['monotonic_s'],
                        start_offset_s=first['monotonic_s']-start,end_offset_s=last['monotonic_s']-end,
                        cpu_runtime_s=(b['cpu_runtime_ns']-a['cpu_runtime_ns'])/1e9,
                        run_queue_wait_s=(b['run_queue_wait_ns']-a['run_queue_wait_ns'])/1e9,
                        timeslices=b['timeslices']-a['timeslices'],
                        states=[r['mpc_main_thread']['state'] for r in valid if first['monotonic_s']<=r['monotonic_s']<=last['monotonic_s']])
            failures.append(details)
summary=dict(completed_tasks=len(tasks),succeeded=sum(t['exit_code']==0 for t in tasks),all_tasks_succeeded=all(t['exit_code']==0 for t in tasks),
    all_stop_verified=all(t['stop_verified'] for t in tasks),trace_complete=all(t['trace_missing']==0 and t['trace_dropped']==0 for t in tasks),
    source_sha256=plan['source_sha256'],resource_samples=samples,main_thread_samples=process_samples,optional_sample_errors=errors,
    failures=failures,interpretation='Sampling brackets include boundary uncertainty. CPU and run-queue counters do not identify message arrival or middleware readiness. No hard-real-time/root-cause claim.')
(base/'summary.json').write_text(json.dumps(summary,indent=2))
(base/'review.md').write_text(f"# Fixed dispatch diagnostic\n\nCompleted {len(tasks)} tasks; {summary['succeeded']} succeeded; all stopped: {summary['all_stop_verified']}. Failures retained.\n\nA late request was rejected before solving. Main-thread samples show continued CPU work during the late-callback interval; this rules out attributing the entire delay to total main-thread scheduling starvation. It does not identify middleware delivery versus executor readiness.\n\nSee summary.json, per-batch timelines and sampled /proc counters. Source and diagnostic scripts are frozen in frozen-source.zip.\n")
print(json.dumps({k:v for k,v in summary.items() if k!='failures'}))
for failure in failures:print(json.dumps(failure.get('sampled_bracket',{})))
