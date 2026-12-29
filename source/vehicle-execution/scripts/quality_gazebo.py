"""Real Gazebo offset/sparse-reference validation with fixed quality gates."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess

from audit_control_run import analyze
from generate_test_routes import make_routes

root = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label', required=True)
    parser.add_argument('--cases', nargs='+', choices=['offset_old_qp','offset_qp','offset_baseline','offset_mirror_qp','irregular_qp'])
    parser.add_argument('--controller-config', help='Explicit candidate settings for QP cases except old-QP comparator')
    parser.add_argument('--offset-speed', type=float, default=.3)
    args = parser.parse_args()
    if not 0 < args.offset_speed <= 1:
        parser.error('offset speed must be in (0,1]')
    destination = root/'reports'/args.label
    destination.mkdir(parents=True, exist_ok=False)
    profile = json.loads((root/'configs/quality-profile.json').read_text())
    old = destination/'old-qp.json'
    old.write_text(json.dumps(dict(position_weight=4, heading_weight=3)))
    cases = [('offset_old_qp','qp', .25, [str(old)]), ('offset_qp','qp', .25, []),
             ('offset_baseline','baseline', .25, []), ('offset_mirror_qp','qp', -.25, []),
             ('irregular_qp','qp', None, [])]
    results = []
    for name, backend, offset, settings in cases:
        if args.cases and name not in args.cases:
            continue
        if offset is None:
            path = make_routes()['C']
            path = [path[i] for i in (0,1,2,5,9,14,20,27,35,44,len(path)-1)]
        else:
            path = [[i*.1, offset] for i in range(51)]
        routes = destination/(name+'-routes.json')
        routes.write_text(json.dumps(dict(frame_id='world', routes={'test':path})))
        command = ['bash', str(root/'scripts/run_gazebo.sh'), '--controller', backend,
                   '--routes', str(routes), '--target', 'test', '--xacro', f'max_speed:={args.offset_speed}' if offset is not None else 'max_speed:=0.8']
        if offset is None:
            command += ['--xacro','wheelbase:=1.2']
        if settings:
            command += ['--controller-config', settings[0]]
        elif backend=='qp' and args.controller_config:
            command += ['--controller-config', args.controller_config]
        process = subprocess.Popen(command,cwd=root,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,start_new_session=True)
        try:
            output,_ = process.communicate(timeout=210)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGTERM)
            try:
                output,_=process.communicate(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL)
                output,_=process.communicate()
        (destination/(name+'.log')).write_text(output)
        runs = [s.split('=',1)[1] for s in output.splitlines() if s.startswith('RUN_DIR=')]
        result = dict(case=name, exit_code=process.returncode, run_dir=runs[-1] if runs else None)
        if runs:
            result['audit'] = analyze(root/runs[-1])
            audit = result['audit']
            gate = profile['irregular_qp' if offset is None else 'recovery']
            result['quality_passed'] = audit['lateral_rms_m']<=gate['lateral_rms_m'] and audit['lateral_max_m']<=gate['lateral_max_m']
            result['execution_passed'] = (process.returncode==0 and audit['status']['state']=='succeeded' and audit['stop_verified']
                                          and audit['online_offline_max_delta_m']<1e-10)
        results.append(result)
        (destination/'summary.json').write_text(json.dumps(results,indent=2))
        print(json.dumps({k:v for k,v in result.items() if k!='audit'}),flush=True)
    grouped = {r['case']:r for r in results}
    ratio = (grouped['offset_qp']['audit']['lateral_rms_m']/grouped['offset_old_qp']['audit']['lateral_rms_m']
             if 'offset_qp' in grouped and 'offset_old_qp' in grouped else None)
    comparison = dict(qp_to_old_rms_ratio=ratio)
    comparison['passed'] = ((ratio is None or ratio<=profile['recovery']['old_qp_rms_ratio']) and
                            all(r.get('execution_passed',False) for r in results) and
                            all(r.get('quality_passed',False) for r in results if r['case']!='offset_old_qp'))
    (destination/'comparison.json').write_text(json.dumps(comparison,indent=2))
    raise SystemExit(0 if comparison['passed'] else 1)


if __name__=='__main__':
    main()
