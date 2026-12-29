"""Audit the final core/batch-TF regression with source, native artifacts and historical failure separation."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import zipfile
import numpy as np
from audit_control_run import analyze

root=Path(__file__).resolve().parents[1]


def read(path):return json.loads((root/path).read_text())


def source_hash():
    h=hashlib.sha256();package=root/'src/vehicle_execution'
    for f in sorted(package.rglob('*.py')):h.update(f.relative_to(package).as_posix().encode());h.update(f.read_bytes())
    return h.hexdigest()


def check_archive(path,identity):
    with zipfile.ZipFile(path) as z:
        return z.testzip() is None and all(hashlib.sha256(z.read(name)).hexdigest()==digest for name,digest in identity['sources'].items())


def main():
    p=argparse.ArgumentParser();p.add_argument('--prefix',required=True);p.add_argument('--output',required=True);a=p.parse_args()
    out=root/'reports'/a.output;out.mkdir(parents=True,exist_ok=False)
    identity=read('cpp/build/build-manifest.json');current=source_hash()
    groups=['default','native','mixed','qp-four','qp-five'];checks=[];timing={}
    for group in groups:
        rows=read(f'reports/{a.prefix}-{group}/matrix.json');metrics={key:[] for key in ['solve_duration_s','control_round_trip_s','server_reference_transform_s']}
        for result in rows:
            check=dict(group=group,case=result['case'],passed=False)
            if result.get('run_dir'):
                run=root/result['run_dir'];manifest=json.loads((run/'manifest.json').read_text());audit=analyze(run)
                runtime=Path(manifest['runtime_dir']);raw=[json.loads(s) for s in (run/'trajectory.jsonl').read_text().splitlines()]
                cfg=manifest['config'];previous=0.;bounds=True
                for row in raw:
                    c=row['control'];delta=c['steer_rad'];acceleration=c['acceleration_mps2']
                    bounds &= (math.isfinite(delta) and math.isfinite(acceleration) and abs(delta)<=cfg['max_steer']+1e-9
                               and abs(acceleration)<=cfg['max_accel']+1e-9 and abs(delta-previous)<=cfg['steer_rate']*cfg['dt']+1e-9)
                    previous=delta
                native_core=group in ('native','mixed');native_guard=group=='native'
                core=manifest['mpc_core_implementation'];guard=manifest['actuator_implementation'];provenance=manifest['source_sha256']==current
                for kind,metadata,required,binary,archive in [('core',core,native_core,'libvehicle_baseline_core.so','mpc-core-source.zip'),
                                                            ('guard',guard,native_guard,'vehicle-actuator-guard','guard-source.zip')]:
                    provenance &= metadata['backend']==('cpp' if required else 'python')
                    if required:
                        provenance &= (metadata['sources']==identity['sources']
                            and hashlib.sha256((runtime/binary).read_bytes()).hexdigest()==metadata['binary_sha256']
                            and metadata['binary_sha256']==identity['artifacts']['libvehicle_baseline_core.so' if kind=='core' else 'vehicle_actuator_guard']
                            and check_archive(runtime/archive,metadata))
                normal=result['case'].startswith('normal_')
                if normal:
                    for key in metrics:metrics[key]+=[r['diagnostic'][key] for r in raw if key in r['diagnostic']]
                time_values=[r['diagnostic']['control_round_trip_s'] for r in raw if 'control_round_trip_s' in r['diagnostic']]
                original_reason={'cancel':'CANCEL_REQUESTED','timeout':'EXECUTION_TIMEOUT','blocked':'NO_PROGRESS','no_progress':'NO_PROGRESS',
                                 'invalid_observation':'STALE_OBSERVATION','solver_failed':'SOLVER_FAILED'}.get(result['case'],'GOAL_VERIFIED')
                tests=dict(execution=result['exit_code']==0 and audit['status']['reason_code']==original_reason and audit['stop_verified'],
                    quality=not normal or (audit['lateral_rms_m']<=.06 and audit['lateral_max_m']<=.15),
                    time=not normal or (bool(time_values) and max(time_values)<.08),
                    bounds=bool(bounds),metrics=audit['online_offline_max_delta_m']<1e-10,
                    provenance=bool(provenance),cleanup=not json.loads((runtime/'cleanup.json').read_text())['remaining_pids'])
                check.update(run_dir=result['run_dir'],rms_m=audit['lateral_rms_m'],max_m=audit['lateral_max_m'],tests=tests,passed=all(tests.values()))
            checks.append(check)
        timing[group]={key:dict(samples=len(values),median_ms=float(np.median(values)*1000),p95_ms=float(np.percentile(values,95)*1000),max_ms=max(values)*1000)
                       for key,values in metrics.items() if values}
    jobs=read(f'reports/{a.prefix}/jobs-matrix.json')+read(f'reports/{a.prefix}/jobs-integration.json')
    acceptance=read(f'reports/{a.prefix}-acceptance/summary.json');parity=read(f'reports/{a.prefix}-parity/summary.json')
    faults={name:read(f'reports/{a.prefix}-{name}/report.json') for name in ['mpc-pause','bridge-pause']}
    http=read(f'reports/{a.prefix}-http/report.json')
    historical=read('reports/cpp-core-20261026-qp-five/matrix.json')
    previous_failures=[r for r in historical if r['exit_code']!=0]
    passed=all(r['passed'] for r in checks) and all(j['exit_code']==0 for j in jobs) and acceptance['passed'] and all(r['passed'] for r in acceptance['results'])
    passed &= parity['passed'] and all(r['passed'] for r in faults.values()) and http['passed']
    result=dict(passed=bool(passed),source_sha256=current,native_identity=identity,matrix_cases=len(checks),matrix_checks=checks,timing=timing,
        fixed_acceptance_cases=acceptance['case_count'],parity=parity,http_checks=len(http['checks']),jobs=jobs,
        prior_qp_timeouts_preserved=previous_failures,scope='Development baseline and optional native FCS core/guard; QP/ROS adaptation still Python; no hard-real-time claim')
    (out/'summary.json').write_text(json.dumps(result,indent=2))
    text=f"# Final core and batch-TF review\n\nPassed: **{passed}**. Source: `{current}`.\n\n"
    text+=f"{len(checks)} matrix cases, {acceptance['case_count']} fixed acceptance rechecks, {len(http['checks'])} HTTP checks, native command/core parity and real faults.\n\n"
    text+='| Mode | Algorithm median ms | Round-trip P95 ms | Max ms | Reference projection P95 ms |\n|---|---:|---:|---:|---:|\n'
    for group,t in timing.items():text+=f"| {group} | {t['solve_duration_s']['median_ms']:.4f} | {t['control_round_trip_s']['p95_ms']:.3f} | {t['control_round_trip_s']['max_ms']:.3f} | {t['server_reference_transform_s']['p95_ms']:.4f} |\n"
    text+='\nThe earlier Python actuator-aware QP normal_B run timed out at 80.38ms and stopped; it remains a failed run. Batched full-quaternion path projection removes repeated per-point affine work; it is numerically checked against tf2, not proof that OS/communication jitter is eliminated. Budget remains 80ms.\n'
    text+='\nNative FCS core preserves the original algorithm and its sampling assumptions. Native core is selected explicitly; ABI mismatch/internal failure rejects control without silent fallback. QP remains Python. Steering-response quality limits from the prior stage remain, including .6m/s, .25m recovery RMS failures.\n'
    (out/'review.md').write_text(text)
    environment=dict(python=sys.version,platform=platform.platform(),native_identity=identity)
    import osqp,scipy
    environment.update(numpy=np.__version__,scipy=scipy.__version__,osqp=osqp.__version__)
    environment['packages']=subprocess.run(['dpkg-query','-W','g++','make','nlohmann-json3-dev','ros-jazzy-rclcpp','ros-jazzy-gz-sim-vendor'],capture_output=True,text=True).stdout
    (out/'environment.json').write_text(json.dumps(environment,indent=2))
    for name in ['linux','windows']:shutil.copy2(root/f'reports/unit-tests-{name}.txt',out/f'unit-tests-{name}.txt')
    shutil.copy2(root/'cpp/build/Testing/Temporary/LastTest.log',out/'native-tests.txt')
    shutil.copy2(root/'cpp/build/build-manifest.json',out/'build-manifest.json')
    with zipfile.ZipFile(out/'source.zip','x',zipfile.ZIP_DEFLATED) as z:
        for directory in ['src','cpp','scripts','tests','configs','description','docs']:
            for f in (root/directory).rglob('*'):
                if f.is_file() and '__pycache__' not in f.parts and not (directory=='cpp' and 'build' in f.relative_to(root/'cpp').parts):z.write(f,f.relative_to(root))
        for name in ['README.md','AGENTS.md']:z.write(root/name,name)
    print(json.dumps(dict(passed=bool(passed),matrix_cases=len(checks),fixed_acceptance_cases=acceptance['case_count'],http_checks=len(http['checks']),timing=timing)))
    raise SystemExit(0 if passed else 1)


if __name__=='__main__':main()
