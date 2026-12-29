"""Close an invalid treatment plan without presenting it as a valid A/B experiment."""
import json
from pathlib import Path

root=Path(__file__).resolve().parents[1];out=root/'reports/transport-trace-20261026/summary.json'
if out.exists():raise SystemExit('Refusing to overwrite invalid experiment record')
groups={}
for mode in ('inherit','UDPv4'):
    directory=root/f'reports/transport-{mode}-20261026';completed=sorted(directory.glob('batch-*/summary.json'))
    tasks=[r for path in completed for r in json.loads(path.read_text())['results']]
    plan=json.loads((directory/'plan.json').read_text())
    plan.update(status='ended_early_invalid_treatment',completed_batches=len(completed),
                tasks_with_completed_reports=len(tasks),planned_tasks_without_completed_reports=12-len(tasks),
                reason='LOCALHOST RMW configures custom SHM+UDP transports; builtin environment selection did not remove DDS shared-memory mappings')
    (directory/'plan.json').write_text(json.dumps(plan,indent=2))
    groups[mode]=dict(completed_batches=len(completed),completed_task_reports=len(tasks),
                      succeeded=sum(r['exit_code']==0 for r in tasks),all_completed_tasks_stopped=all(r['stop_verified'] for r in tasks))
audit=json.loads((root/'reports/transport-trace-20261026/actual-transport-ready.json').read_text())
result=dict(treatment_valid=False,groups=groups,completed_task_reports=sum(g['completed_task_reports'] for g in groups.values()),
            planned_tasks=24,initial_observation_too_early=True,initialized_transport_audit_passed=audit['passed'],
            conclusion='Cannot compare UDP-only and default transport from these tasks. All raw reports and frozen sources are retained. Corrected XML-profile experiment uses separate labels.')
out.write_text(json.dumps(result,indent=2))
(out.parent/'review.md').write_text('# Invalid builtin-transport experiment\n\nTreatment valid: **false**. LOCALHOST RMW overrides builtin transports; initialized process inspection still found DDS shared-memory mappings despite the UDPv4 variable.\n\n20 completed task reports are retained; 4 planned tasks have no completed report. Scheduler stop, initial too-early observation and initialized counterexample are preserved. These tasks cannot establish a UDP-versus-SHM timing effect.\n\nCorrected explicit loopback XML profile tests are saved under transport-profile-* labels.\n')
print(json.dumps(result,indent=2))
