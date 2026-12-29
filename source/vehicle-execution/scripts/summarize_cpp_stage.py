"""Independent native stage provenance and result checks; keep original infrastructure failure explicit."""
import hashlib
import json
from pathlib import Path
import shutil
import zipfile
import numpy as np
from audit_control_run import analyze

root=Path(__file__).resolve().parents[1]
out=root/'reports/cpp-guard-20261026-final'
out.mkdir(parents=True,exist_ok=False)
def read(relative):return json.loads((root/relative).read_text())
identity=read('cpp/build/build-manifest.json')
package=root/'src/vehicle_execution';h=hashlib.sha256()
for f in sorted(package.rglob('*.py')):h.update(f.relative_to(package).as_posix().encode());h.update(f.read_bytes())
current=h.hexdigest()
matrices={mode:read(f'reports/cpp-guard-20261026-{mode}/matrix.json') for mode in ['baseline','four','five']}
checks=[];timing={}
for mode,results in matrices.items():
    samples=[]
    for r in results:
        check=dict(mode=mode,case=r['case'],passed=False)
        if r.get('run_dir'):
            run=root/r['run_dir'];manifest=json.loads((run/'manifest.json').read_text());audit=analyze(run)
            native=manifest.get('actuator_implementation',{});runtime=Path(manifest['runtime_dir'])
            binary=runtime/'vehicle-actuator-guard'
            provenance=(native==identity and binary.exists() and hashlib.sha256(binary.read_bytes()).hexdigest()==identity['binary_sha256']
                        and (runtime/'guard-source.zip').exists() and manifest['source_sha256']==current)
            raw=[json.loads(s) for s in (run/'trajectory.jsonl').read_text().splitlines()]
            normal=r['case'].startswith('normal_')
            times=[row['diagnostic']['control_round_trip_s'] for row in raw if 'control_round_trip_s' in row['diagnostic']]
            quality=(not normal or (audit['lateral_rms_m']<=.06 and audit['lateral_max_m']<=.15))
            timing_pass=not normal or (bool(times) and max(times)<.08)
            if normal:samples+=times
            cleanup=json.loads((runtime/'cleanup.json').read_text())
            check.update(run_dir=r['run_dir'],native_provenance=provenance,quality_passed=quality,timing_passed=timing_pass,
                rms_m=audit['lateral_rms_m'],stopped=audit['stop_verified'],metric_agreement=audit['online_offline_max_delta_m']<1e-10,
                cleaned=not cleanup['remaining_pids'])
            check['passed']=r['exit_code']==0 and provenance and quality and timing_pass and check['stopped'] and check['metric_agreement'] and check['cleaned']
        checks.append(check)
    timing[mode]=dict(samples=len(samples),p95_ms=float(np.percentile(samples,95)*1000),max_ms=max(samples)*1000)
jobs_matrix=read('reports/cpp-guard-20261026/jobs-matrix.json');jobs_integration=read('reports/cpp-guard-20261026/jobs-integration.json')
first_bridge=read('reports/cpp-guard-20261026-bridge_pause/report.json')
recheck=read('reports/cpp-guard-20261026-bridge-recheck/report.json')
faults={case:read(f'reports/cpp-guard-20261026-{case}/report.json') for case in ['mpc_pause','bad_result','duplicate_observation']}
http=read('reports/cpp-guard-20261026-http/report.json');lifecycle=read('reports/cpp-guard-20261026-lifecycle/report.json')
acceptance=read('reports/cpp-guard-20261026-acceptance/summary.json');parity=read('reports/cpp-guard-20261026/parity-result.json')
corrected_jobs=all(j['exit_code']==0 for j in jobs_matrix) and all(j['exit_code']==0 for j in jobs_integration if j['job']!='bridge_pause')
infrastructure_documented=first_bridge['passed']==False and first_bridge['saved_status']['state']=='not_started'
passed=(all(c['passed'] for c in checks) and corrected_jobs and all(r['passed'] for r in faults.values()) and recheck['passed']
        and infrastructure_documented and http['passed'] and lifecycle['passed'] and acceptance['passed'] and all(r['passed'] for r in acceptance['results']) and parity['passed'])
result=dict(passed=passed,python_source_sha256=current,native_identity=identity,matrix_cases=len(checks),matrix_checks=checks,
    original_integration_batch_passed=all(j['exit_code']==0 for j in jobs_integration),corrected_validation_passed=passed,
    original_bridge_failure=first_bridge,corrected_bridge=recheck,normal_timing=timing,acceptance_cases=acceptance['case_count'],
    parity_samples=parity['samples'],http_checks=len(http['checks']),jobs_matrix=jobs_matrix,jobs_integration=jobs_integration,
    scope='Native actuator guard only; MPC and execution remain Python; no hard-real-time or real-vehicle claim')
(out/'summary.json').write_text(json.dumps(result,indent=2))
text=f"# C++ actuator guard review\n\nCorrected stage passed: **{passed}**. Original integration batch passed: **{result['original_integration_batch_passed']}**.\n\n"
text+=f"{len(checks)} real matrix cases; {acceptance['case_count']} fixed acceptance runs; {parity['samples']} command parity cases; {len(http['checks'])} HTTP checks.\n\n"
text+='The first bridge-pause probe exited before fault injection due to global directory-difference instance discovery. Its not_started result remains failed. Own-log instance discovery was fixed, then an independent bridge-pause recheck passed while another matrix ran. This does not erase the original failure.\n\n'
text+='| Controller | Samples | P95 ms | Max ms |\n|---|---:|---:|---:|\n'
for name,t in timing.items():text+=f"| {name} | {t['samples']} | {t['p95_ms']:.3f} | {t['max_ms']:.3f} |\n"
text+=f"\nPython source: `{current}`. Native binary: `{identity['binary_sha256']}`. Per-run native source and binary snapshots were checked.\n"
text+='\nDefault backend remains Python. Select with --guard cpp. Steering feedback/actuator-aware MPC quality boundaries from the prior stage remain unchanged, including the .6m/s, .25m offset failure. This is a native protection-runtime slice, not complete MPC migration.\n'
(out/'review.md').write_text(text)
for name in ['linux','windows']:shutil.copy2(root/f'reports/unit-tests-{name}.txt',out/f'unit-tests-{name}.txt')
shutil.copy2(root/'cpp/build/Testing/Temporary/LastTest.log',out/'native-tests.txt')
shutil.copy2(root/'cpp/build/build-manifest.json',out/'build-manifest.json')
with zipfile.ZipFile(out/'source.zip','x',zipfile.ZIP_DEFLATED) as z:
    for directory in ['src','cpp','scripts','tests','configs','description','docs']:
        for f in (root/directory).rglob('*'):
            if f.is_file() and '__pycache__' not in f.parts and not (directory=='cpp' and 'build' in f.relative_to(root/'cpp').parts):z.write(f,f.relative_to(root))
    for name in ['README.md','AGENTS.md']:z.write(root/name,name)
print(json.dumps(dict(passed=passed,matrix_cases=len(checks),acceptance_cases=acceptance['case_count'],http_checks=len(http['checks']),timing=timing)))
raise SystemExit(0 if passed else 1)
