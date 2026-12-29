"""Correlate client records and server request events; do not invent missing phases."""
import argparse
import json
from pathlib import Path


def analyze(records,trace_directory):
    trace_directory=Path(trace_directory)
    summary=json.loads((trace_directory/'mpc-request-trace-summary.json').read_text())
    events=[json.loads(s) for s in (trace_directory/'mpc-request-trace.jsonl').read_text().splitlines()]
    grouped={}
    for event in events:grouped.setdefault(event['request_id'],[]).append(event)
    results=[]
    for record in records:
        diagnostic=record.get('diagnostic',{});identity=diagnostic.get('mpc_request_id')
        if not identity:continue
        rows=grouped.get(identity,[])
        received=next((r for r in rows if r['event']=='received'),None)
        controller=next((r for r in rows if r['event']=='controller_start'),None)
        reply=next((r for r in reversed(rows) if r['event']=='reply_published'),None)
        published=reply.get('publish_finished_monotonic_s',reply['monotonic_s']) if reply else None
        sent=diagnostic['client_started_monotonic_s']
        deadline=sent+diagnostic['control_budget_s']
        error=diagnostic.get('controller_error',record.get('error'))
        if not error:classification='accepted'
        elif received is None:classification='no_server_callback_record'
        elif received['callback_entered_monotonic_s']>=deadline:classification='request_callback_after_deadline'
        elif reply and published>=deadline:classification='server_reply_after_deadline'
        elif reply:classification='return_path_or_client_dispatch'
        else:classification='incomplete_server_trace'
        result=dict(request_id=identity,case=record.get('case'),error=error,classification=classification,
            server_events=rows,request_transport_and_server_dispatch_s=received['callback_entered_monotonic_s']-sent if received else None,
            callback_to_controller_s=controller['monotonic_s']-received['callback_entered_monotonic_s'] if controller and received else None,
            controller_to_reply_s=published-controller['monotonic_s'] if reply and controller else None,
            reply_to_receive_s=diagnostic['result_received_monotonic_s']-published if reply and diagnostic.get('result_received_monotonic_s') else None)
        results.append(result)
    return dict(requests=len(results),missing_server_records=sum(not r['server_events'] for r in results),
        dropped=summary['dropped'],results=results,
        interpretation='Callback entry includes transport + server executor dispatch; reply timestamp follows publish and may follow receiver by microseconds. No hard-real-time/root-cause claim from missing data.')


def main():
    p=argparse.ArgumentParser();g=p.add_mutually_exclusive_group(required=True);g.add_argument('--run-dir');g.add_argument('--results')
    p.add_argument('--trace-dir');p.add_argument('--output',required=True);a=p.parse_args()
    if a.run_dir:
        run=Path(a.run_dir);records=[json.loads(s) for s in (run/'trajectory.jsonl').read_text().splitlines()]
        trace=a.trace_dir or json.loads((run/'manifest.json').read_text())['runtime_dir']
    else:
        records=json.loads(Path(a.results).read_text());trace=a.trace_dir
        if not trace:p.error('--results requires --trace-dir')
    result=analyze(records,trace);output=Path(a.output)
    if output.exists():raise SystemExit('Refusing to overwrite trace analysis')
    output.write_text(json.dumps(result,indent=2))
    print(json.dumps({k:v for k,v in result.items() if k!='results'}))


if __name__=='__main__':main()
