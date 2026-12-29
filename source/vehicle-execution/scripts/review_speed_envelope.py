"""Freeze-scope review; raw trajectory checks, identities and cleanup required."""
import hashlib
import json
from pathlib import Path

root=Path(__file__).resolve().parents[1]
out=root/'reports/speed-envelope-20261026'
if (out/'review-summary.json').exists():raise SystemExit('refuse overwrite')
read=lambda p:json.loads(p.read_text())
smooth=read(root/'reports/speed-envelope-20261026-smooth/summary.json')
old_routes=read(root/'reports/speed-envelope-20261026-recovery/summary.json')
source=smooth['plan']['source_sha256'];settings=smooth['plan']['controller_settings']
checks=dict(smooth=smooth['completed'] and smooth['passed'],old_routes=old_routes['completed'] and old_routes['passed'],
            same_stage_source=old_routes['plan']['source_sha256']==source,
            same_stage_settings=old_routes['plan']['controller_settings']==settings)
hashes={};normal=[]
for item in smooth['results']+old_routes['results']:
    directory=root/item['run_dir'];manifest=read(directory/'manifest.json')
    rows=[json.loads(x) for x in (directory/'trajectory.jsonl').read_text().splitlines()]
    computed=[r['diagnostic'] for r in rows if r['diagnostic'].get('solver_status')=='finite_candidates_optimal']
    valid=bool(computed) and all(d.get('curve_speed_profile')=='braking_envelope'
        and 0<=d['curve_speed_limit_mps']<=d['curve_window_limit_mps']+1e-12 for d in computed)
    checks[item['case']+'_online_envelope']=valid
    checks[item['case']+'_source']=manifest['source_sha256']==source
    normal.append(dict(case=item['case'],passed=item['passed'] and valid,lateral_rms_m=item['lateral_rms_m'],
        lateral_max_m=item['lateral_max_m'],max_round_trip_s=item['timing']['max_s'],
        speed_window=item.get('tracking_window'),phases=item.get('phases'),run_dir=item['run_dir']))
    for name in ('manifest.json','report.json','trajectory.jsonl'):
        p=directory/name;hashes[str(p.relative_to(root))]=hashlib.sha256(p.read_bytes()).hexdigest()
default=read(root/'reports/speed-envelope-20261026-default/matrix.json')
for item in default:
    m=read(root/item['run_dir']/'manifest.json');r=item['report']
    checks['default_'+item['case']]=item['exit_code']==0 and r['status']['state']=='succeeded' and r['stop_verified'] and r['lateral_rms_m']<=.06 and r['max_cross_track_error_m']<=.15 and r['max_control_round_trip_s']<.08 and m['controller_settings']=={} and m['source_sha256']==source and not read(Path(m['runtime_dir'])/'cleanup.json')['remaining_pids']
for name in ('mpc_pause','bridge_pause'):
    r=read(root/f'reports/speed-envelope-20261026-{name}/report.json');m=read(root/r['run_dir']/'manifest.json')
    checks[name]=r['passed'] and r['probe_thread_joined'] and not r['probe_thread_errors'] and m['source_sha256']==source and m['controller_settings']==settings and not read(Path(m['runtime_dir'])/'cleanup.json')['remaining_pids']
reference=read(out/'reference-comparison.json')
checks['reference_property']=reference['never_above_old'] and reference['earlier_reduction']
checks['linux_tests']='\nOK\n' in (out/'unit-tests-linux-final.log').read_text()
checks['process_cleanup']=not (out/'process-audit.txt').read_text().strip()
result=dict(passed=all(checks.values()),checks=checks,source_sha256=source,settings=settings,normal=normal,
    worst_lateral_rms_m=max(x['lateral_rms_m'] for x in normal),worst_lateral_max_m=max(x['lateral_max_m'] for x in normal),
    worst_round_trip_s=max(x['max_round_trip_s'] for x in normal),evidence_sha256=hashes,
    default_changed=False,communication_root_closed=False,visual_verified=False)
(out/'review-summary.json').write_text(json.dumps(result,indent=2))
lines=['# 前视窗口制动包络：固定范围开发回归','',f"限定范围通过：{result['passed']}。源码：{source}。",'',
    '## 开发与判断','',
    '新增显式braking_envelope，在旧曲率窗口前按距离降低速度目标，与旧限速取小值；不修改出弯恢复、默认、权重、门槛或物理约束。测试路线在scripts生成，源码仅接收外部路径。',
    f"同状态原混合路线按1cm采样，旧参考最大相邻变化{reference['max_adjacent_window_delta_mps']:.5f}m/s，新参考{reference['max_adjacent_envelope_delta_mps']:.5f}m/s；新值从未高于旧值且提前下降。这是算法参考对照，不是实际制动改善测量。",'',
    '## 固定清单','', '| 场景 | 通过 | 横向RMS m | 横向最大 m | 最大往返 ms |','|---|---|---|---|---|']
for x in normal:lines.append(f"| {x['case']} | {x['passed']} | {x['lateral_rms_m']:.5f} | {x['lateral_max_m']:.5f} | {x['max_round_trip_s']*1000:.2f} |")
lines+=['','## 验证结束与边界','',
    '新六场景、原八场景、默认ABC、两类真实暂停和源码测试及身份/清理审计完成后，本轮清单结束。通过限定于这些场景；没有承诺全工况、长期可靠性、硬实时、实车或认证安全。',
    '速度门槛评价相对局部目标；起步/终点全程最大速度误差单独保留，不与固定速度窗口混淆。包络使用名义max_accel，不保证真实执行器可达。',
    '这是开发回归。任何失败保留，不追加重试至过；历史通信ISSUE-029、视觉ISSUE-035仍独立开放。默认未提升，C++/QP未新增该模式。',
    '后续进入人工审查与演示验收；只有新的明确需求或失败证据才开启下一轮，不继续无限扩充验证。']
(out/'review.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
print(json.dumps({k:v for k,v in result.items() if k not in ('normal','evidence_sha256')}))
raise SystemExit(0 if result['passed'] else 1)
