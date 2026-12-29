"""Verify immutable evidence and export this control-layer iteration summary."""
import hashlib
import json
from pathlib import Path
import re
import statistics

root = Path(__file__).resolve().parents[1]
destination = root/'reports/control-iteration-20261025'

def read(path):
    return json.loads((root/path).read_text(encoding='utf-8'))

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

source = hashlib.sha256()
for file in sorted((root/'src/vehicle_execution').rglob('*.py')):
    source.update(file.relative_to(root/'src/vehicle_execution').as_posix().encode())
    source.update(file.read_bytes())
source_hash = source.hexdigest()
matrix = read('reports/control-verified-20261025/matrix.json')
assert len(matrix)==9
checked = []
latencies = []
runtime_directories = set()

def verify_run(directory):
    manifest = read(directory+'/manifest.json')
    assert manifest['source_sha256']==source_hash, directory
    runtime = Path(manifest['runtime_dir'])
    assert digest(runtime/'vehicle.urdf')==manifest['robot_description_sha256']
    assert digest(runtime/'world.sdf')==manifest['world_sha256']
    assert digest(runtime/'vehicle.urdf.xacro')==manifest['xacro_sha256']
    assert read(str(runtime/'cleanup.json'))['remaining_pids']==[]
    for log in runtime.glob('*.log'):
        assert 'Traceback' not in log.read_text(errors='replace'), str(log)
    runtime_directories.add(str(runtime))
    return manifest

for case in matrix:
    assert case['exit_code']==0 and case['report']['stop_verified'], case['case']
    manifest = verify_run(case['run_dir'])
    assert case['report']['final_evidence']['measurement_age_s'] <= manifest['config']['observation_max_age']
    rows = [json.loads(line) for line in (root/case['run_dir']/'trajectory.jsonl').read_text().splitlines()]
    if case['case'].startswith('normal_'):
        assert not any('controller_error' in row['diagnostic'] for row in rows)
        latencies.extend(row['diagnostic']['control_round_trip_s'] for row in rows if 'control_round_trip_s' in row['diagnostic'])
    checked.append(dict(case=case['case'], state=case['report']['status']['state'],
                        reason=case['report']['status']['reason_code'], stop_verified=True,
                        run_dir=case['run_dir']))

fault_labels = ['control-mpc-pause-verified-20261025', 'control-bad-result-discovery-final-20261025',
                'control-bridge-verified-20261025', 'control-duplicate-ready-verified-20261025']
faults = []
for label in fault_labels:
    report = read('reports/'+label+'/report.json')
    assert report['passed'] and report['report_stop_verified'], label
    assert report['status']==report['saved_status'], label
    verify_run(report['run_dir'])
    faults.append(report)
life = read('reports/control-lifecycle-verified-20261025/report.json')
assert life['passed']
for key in ('parallel_default','parallel_override'):
    verify_run(life[key]['run_dir'])
for key in ('startup_failure','signal_exit','guard_exit'):
    runtime = Path(life[key]['runtime_dir'])
    assert read(str(runtime/'cleanup.json'))['remaining_pids']==[]
    runtime_directories.add(str(runtime))
api = read('reports/api-control-verified-20261025/report.json')
assert api['passed']
live = read('reports/control-iteration-20261025/rviz-live/live-topics.json')
assert live['passed']
verify_run('runs/gazebo/daf44d766e544df9a59f8d13a13205a8')
before = read('reports/control-iteration-20261025/before.json')
after = read('reports/control-iteration-20261025/after.json')
assert after['malformed_json_escapes_callback'] is False
assert after['nonfinite_controller_rejected']
assert after['missing_result']['wall_wait_s'] < 0.2
assert after['regressed_stamp']==dict(tf_published=0,valid_receive_time_refreshed=False)
linux = (root/'reports/unit-tests-linux.txt').read_text()
windows = (root/'reports/unit-tests-windows.txt').read_text()
assert 'Ran 40 tests' in linux and '\nOK\n' in linux
assert 'Ran 40 tests' in windows and 'skipped=13' in windows
for name in ('linux','windows'):
    (destination/f'unit-tests-{name}.txt').write_text((root/f'reports/unit-tests-{name}.txt').read_text(),encoding='utf-8')
summary = dict(passed=True, scope='control computation and execution; no planner expansion',
               source_sha256=source_hash, linux_tests=dict(passed=40,skipped=0),
               windows_tests=dict(passed=27,skipped_platform=13), cases=checked,
               normal_control_round_trip=dict(samples=len(latencies), median_s=statistics.median(latencies),
                                               p95_s=statistics.quantiles(latencies,n=100,method='inclusive')[94],
                                               max_s=max(latencies), default_budget_s=0.08),
               missing_result_wait_before_s=before['missing_result']['wall_wait_s'],
               missing_result_wait_after_s=after['missing_result']['wall_wait_s'],
               faults=faults, lifecycle_report='reports/control-lifecycle-verified-20261025/report.json',
               api_calls=len(api['checks']), rviz_live=live, verified_runtime_directories=sorted(runtime_directories),
               known_review_items=['One observed 80.17ms MPC timeout before fault injection: failed closed; not a hard-real-time guarantee.',
                                   'Guard timeout counters include startup and do not distinguish all operating phases.',
                                   'No real hardware, frozen independent acceptance or new Gazebo appearance verification.',
                                   'Internal JSON deadline uses same-host monotonic clock; distributed hosts are not supported.'])
(destination/'summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig, axes = plt.subplots(1,3,figsize=(14,4.5),constrained_layout=True)
waits = [summary['missing_result_wait_before_s'],summary['missing_result_wait_after_s']]
axes[0].bar(['Before','After'],waits,color=['#e76f51','#2a9d8f'])
axes[0].set(title='Missing result: measured wait',ylabel='Wall-clock seconds')
for index,value in enumerate(waits):
    axes[0].text(index,value,f'{value:.3f}s',ha='center',va='bottom')
axes[1].hist([v*1000 for v in latencies],bins=20,color='#277da8')
axes[1].axvline(80,color='#e76f51',linestyle='--',label='80ms budget')
axes[1].set(title=f'Normal A/B/C round trips (n={len(latencies)})',xlabel='Milliseconds',ylabel='Samples')
axes[1].legend()
bridge_before = read('reports/control-bridge-before-20261025/report.json')['independent_speed_while_bridge_paused']
bridge_after = next(f for f in faults if f['case']=='bridge_pause')['independent_speed_while_bridge_paused']
axes[2].bar(['Before','After'],[bridge_before,bridge_after],color=['#e76f51','#2a9d8f'])
axes[2].set(title='Speed while bridge paused (1.5s)',ylabel='Gazebo measured m/s')
for index,value in enumerate((bridge_before,bridge_after)):
    axes[2].text(index,value,f'{value:.3f}',ha='center',va='bottom')
fig.suptitle('Local control-layer regression evidence; not a hardware / hard-real-time guarantee')
fig.savefig(destination/'control-regression.png',dpi=160)
print(json.dumps(dict(passed=True,source_sha256=source_hash,normal_round_trip=summary['normal_control_round_trip'],api_calls=summary['api_calls'])))
