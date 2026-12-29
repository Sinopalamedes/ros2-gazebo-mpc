"""Review the frozen closeout list; distinguish numerical gates and open risks."""
import hashlib
import argparse
import json
import re
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
from vehicle_execution.control.longitudinal_metrics import summarize

parser=argparse.ArgumentParser();parser.add_argument('--label',default='python-closeout-20261026')
options=parser.parse_args();label=options.label
if not re.fullmatch(r'[A-Za-z0-9_-]+',label):parser.error('label must be a directory name')
out=root/'reports'/label
if (out/'review-summary.json').exists():raise SystemExit('refuse overwrite')
read=lambda p:json.loads(p.read_text())
plan=read(out/'final-plan.json');source=plan['source_sha256'];expected=plan['dynamic_settings']
checks={};normals=[];hashes={}


def identity(run,settings):
    directory=root/run;m=read(directory/'manifest.json')
    ok=m['source_sha256']==source and m['controller_settings']==settings
    ok &= all(m[k]['backend']=='python' for k in ('actuator_implementation','mpc_core_implementation','mpc_node_implementation'))
    ok &= not read(Path(m['runtime_dir'])/'cleanup.json')['remaining_pids']
    for name in ('manifest.json','report.json','trajectory.jsonl'):
        p=directory/name;hashes[str(p.relative_to(root))]=hashlib.sha256(p.read_bytes()).hexdigest()
    return bool(ok),m


for repeat in (1,2):
    matrix=read(root/f'reports/{label}-default-{repeat}/matrix.json')
    checks[f'default_{repeat}_count']=len(matrix)==3
    for item in matrix:
        r=item['report'];ok,m=identity(item['run_dir'],{})
        rows=[json.loads(x) for x in (root/item['run_dir']/'trajectory.jsonl').read_text().splitlines()]
        metrics=summarize(rows,m['reference_paths'][0],m['config'])
        c=dict(identity=ok,execution=item['exit_code']==0 and r['status']['state']=='succeeded',stop=r['stop_verified'],
            lateral=r['lateral_rms_m']<=.06 and r['max_cross_track_error_m']<=.15,timing=r['max_control_round_trip_s']<.08,
            terminal=metrics['terminal_abs_error_m']<=.2,overshoot=metrics['max_overshoot_m']<=.1,
            final_speed=metrics['final_speed_mps']<=.05)
        key=f"default_{repeat}_{item['case']}";checks[key]=all(c.values())
        normals.append(dict(case=key,passed=checks[key],checks=c,run_dir=item['run_dir'],
            lateral_rms_m=r['lateral_rms_m'],lateral_max_m=r['max_cross_track_error_m'],
            round_trip_s=r['max_control_round_trip_s'],longitudinal=metrics))
speed=read(root/f'reports/{label}-speed/summary.json')
checks['speed_stage']=speed['completed'] and speed['passed'] and len(speed['results'])==8
for item in speed['results']:
    item=dict(item)
    if not item.get('run_dir'):
        log=(root/f'reports/{label}-speed'/f"{item['case']}.log").read_text()
        runs=[line.split('=',1)[1] for line in log.splitlines() if line.startswith('RUN_DIR=')]
        if not runs:raise ValueError('MISSING_RAW_RUN: '+item['case'])
        item['run_dir']=runs[-1]
    ok,m=identity(item['run_dir'],expected);checks['speed_identity_'+item['case']]=ok
    if 'metrics' not in item:
        report=read(root/item['run_dir']/'report.json')
        rows=[json.loads(x) for x in (root/item['run_dir']/'trajectory.jsonl').read_text().splitlines()]
        item.update(metrics=summarize(rows,m['reference_paths'][0],m['config']),checks=dict(audit_completed=False),
            lateral_rms_m=report['lateral_rms_m'],lateral_max_m=report['max_cross_track_error_m'],
            timing=dict(max_s=report['max_control_round_trip_s']))
    normals.append(dict(case=item['case'],passed=item['passed'] and ok,checks=item['checks'],run_dir=item['run_dir'],
        lateral_rms_m=item['lateral_rms_m'],lateral_max_m=item['lateral_max_m'],round_trip_s=item['timing']['max_s'],
        longitudinal=item['metrics'],window=item.get('window'),phases=item.get('phases')))
faults={}
for name in ('mpc_pause','bridge_pause'):
    r=read(root/f'reports/{label}-{name}/report.json');ok,_=identity(r['run_dir'],expected)
    checks[name]=r['passed'] and r['probe_thread_joined'] and not r['probe_thread_errors'] and ok
    faults[name]=dict(passed=checks[name],run_dir=r['run_dir'])
api=read(root/f'reports/{label}-api/report.json');ok,_=identity(api['run_dir'],expected)
checks['api']=api['passed'] and ok
for platform in ('linux','windows'):
    p=out/f'unit-tests-{platform}.log'
    data=p.read_bytes();text=data.decode('utf-16') if data.startswith((b'\xff\xfe',b'\xfe\xff')) else data.decode('utf-8-sig')
    checks['tests_'+platform]='\nOK' in text and '\nFAILED' not in text
checks['cleanup']=not (out/'process-audit.txt').read_text().strip()
digest=hashlib.sha256()
for p in sorted((root/'src/vehicle_execution').rglob('*.py')):
    digest.update(p.relative_to(root/'src/vehicle_execution').as_posix().encode());digest.update(p.read_bytes())
checks['source_still_frozen']=digest.hexdigest()==source
result=dict(numerical_passed=all(checks.values()),checks=checks,source_sha256=source,
    normal_tasks=len(normals),normal_passed=sum(r['passed'] for r in normals),normal=normals,faults=faults,
    api=dict(passed=checks['api'],calls=len(api['checks']),run_dir=api['run_dir']),
    worst_lateral_rms_m=max(r['lateral_rms_m'] for r in normals),worst_lateral_max_m=max(r['lateral_max_m'] for r in normals),
    worst_round_trip_s=max(r['round_trip_s'] for r in normals),evidence_sha256=hashes,
    historical_timeout_root_closed=False,visual_verified=False,default_controller_changed=False)
(out/'review-summary.json').write_text(json.dumps(result,indent=2))
lines=['# Python基线收口：冻结数值验收','',
    f"数值清单通过：{result['numerical_passed']}；正常任务{result['normal_passed']}/{result['normal_tasks']}。源码：{source}。",'',
    '## 改动与证据边界','',
    'MPC增加接收校验结束、请求入队与计算入口的wall/线程CPU/进程CPU记录。诊断默认A三次全部通过，未复现历史长空档；诊断批次不拼入正式验收。',
    '本机rclpy源码确认原spin_once(node)每次加入/移除节点并重建等待集；改为节点生命周期内固定SingleThreadedExecutor注册一次，退出统一清理。生命周期测试覆盖多轮执行、回调异常、工厂失败。',
    '首批固定注册仍出现默认B超时：校验0.123ms，pending等待439ms而线程CPU6.8ms，未执行控制。失败批次python-closeout-20261026完整保留；后续有效请求在receive立即尝试compute，只有精确时间戳TF未到才定时器重试，两项测试验证即时计算及延后TF仍可恢复。',
    '这项修正消除重复注册操作，但没有证据证明其为历史502～804ms空档唯一根因。ISSUE-029不得因本批通过而宣称永久根治；原五次失败及原始诊断均保留。', '',
    '## 正常场景','', '| 场景 | 通过 | 横向RMS m | 最大偏差 m | 最大往返 ms |','|---|---|---|---|---|']
for r in normals:lines.append(f"| {r['case']} | {r['passed']} | {r['lateral_rms_m']:.5f} | {r['lateral_max_m']:.5f} | {r['round_trip_s']*1000:.2f} |")
lines+=['','## 收口边界','',
    '默认ABC两轮、联合动态八场景、两类真实暂停保护、HTTP/生命周期、源码测试及身份/清理构成本轮冻结数值清单。画面另存visual-review.json后单独判断，不以数值通过替代实际画面。',
    '包络、S弯、高速、大偏差、QP扩展和C++迁移不属于本次基线门槛。默认控制器、80ms预算及所有质量/停车门槛未变。',
    '有限批次通过表示所测配置与场景通过，不保证长期或硬实时；历史根因风险、视觉验收与正式进入C++的结论以PST/KIL为准。']
(out/'review.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
print(json.dumps({k:v for k,v in result.items() if k not in ('normal','evidence_sha256')}))
sys.exit(0 if result['numerical_passed'] else 1)
