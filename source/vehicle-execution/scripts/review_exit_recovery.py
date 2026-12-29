"""Same-gate exit recovery review, including lateral/parking tradeoffs."""
import hashlib
import json
from pathlib import Path

root=Path(__file__).resolve().parents[1];out=root/'reports/exit-recovery-20261026'
destination=out/'review-summary.json'
if destination.exists():raise SystemExit('refuse overwrite')
stage=json.loads((root/'reports/exit-recovery-dynamic-20261026-final/summary.json').read_text())
instant=json.loads((root/'reports/exit-recovery-20261026-final/summary.json').read_text())
old=json.loads((root/'reports/desired-speed-20261026-final/summary.json').read_text())
reference=next(r for r in old['results'] if r['case']=='transition_left_0.8')
source=stage['plan']['source_sha256'];expected=stage['plan']['controller_settings']
default=json.loads((root/'reports/exit-recovery-20261026-default/matrix.json').read_text())
new_mode=json.loads((root/'reports/exit-recovery-20261026-new-mode/matrix.json').read_text())
compatibility=[];hashes={}
for item in default+new_mode:
    run=root/item['run_dir'];manifest=json.loads((run/'manifest.json').read_text());report=item['report']
    settings={} if item in default else expected
    checks=dict(execution=item['exit_code']==0 and report['status']['state']=='succeeded',stopped=report['stop_verified'],
        lateral=report['lateral_rms_m']<=.06 and report['max_cross_track_error_m']<=.15,timing=report['max_control_round_trip_s']<.08,
        settings=manifest['controller_settings']==settings,source=manifest['source_sha256']==source,
        cleanup=not json.loads((Path(manifest['runtime_dir'])/'cleanup.json').read_text())['remaining_pids'])
    if settings:
        checks['actual_feedback']=report['samples']>0 and report['aligned_joint_samples']/report['samples']>=.95
    compatibility.append(dict(case=item['case'],mode='default' if item in default else 'recovery',run_dir=item['run_dir'],
                              checks=checks,passed=all(checks.values())))
faults={}
for name in ('mpc_pause','bridge_pause'):
    r=json.loads((root/f'reports/exit-recovery-20261026-{name}/report.json').read_text())
    m=json.loads((root/r['run_dir']/'manifest.json').read_text())
    checks=dict(probe=r['passed'] and r['probe_thread_joined'] and not r['probe_thread_errors'],
        source=m['source_sha256']==source,settings=m['controller_settings']==expected,
        cleanup=not json.loads((Path(m['runtime_dir'])/'cleanup.json').read_text())['remaining_pids'])
    faults[name]=dict(passed=all(checks.values()),checks=checks,run_dir=r['run_dir'],independent_speed_mps=r.get('independent_speed_while_bridge_paused'))
api=json.loads((root/'reports/exit-recovery-20261026-api/report.json').read_text())
api_ok=api['passed'] and api['source_sha256']==source and api['controller_settings']==expected
diagnosis=json.loads((out/'diagnosis.json').read_text())
result=dict(completed=stage['completed'],stage_passed=stage['passed'],
    instant_stage_passed=instant['passed'],instant_stage_passed_tasks=sum(r['passed'] for r in instant['results']),
    overall_numerical_passed=stage['passed'] and all(r['passed'] for r in compatibility) and all(r['passed'] for r in faults.values()) and api_ok,
    normal_results=stage['results'],old_reference=reference,source_sha256=source,
    compatibility=compatibility,real_faults=faults,api=dict(passed=api_ok,calls=len(api['checks']),run_dir=api['run_dir']),
    diagnosis_next_response_rms_mps=diagnosis['next_response_rms_mps'],
    worst_lateral_rms_m=max(r['lateral_rms_m'] for r in stage['results']),
    worst_lateral_max_m=max(r['lateral_max_m'] for r in stage['results']),
    worst_overshoot_m=max(r['metrics']['max_overshoot_m'] for r in stage['results']),
    worst_round_trip_s=max(r['timing']['max_s'] for r in stage['results']),
    default_changed=False,communication_root_closed=False,visual_verified=False)
result['worst_feedback_coverage']=min(
    json.loads((root/r['run_dir']/'report.json').read_text())['aligned_joint_samples']/r['metrics']['observation_samples']
    for r in stage['results'])
for item in stage['results']+compatibility+list(faults.values())+[api]:
    directory=root/item['run_dir']
    for name in ('manifest.json','report.json','trajectory.jsonl'):
        file=directory/name;hashes[str(file.relative_to(root))]=hashlib.sha256(file.read_bytes()).hexdigest()
result['evidence_sha256']=hashes
destination.write_text(json.dumps(result,indent=2))
lines=['# ISSUE-042 出弯速度恢复开发','',
    f"固定八场景通过：{stage['passed']}；含兼容/真实暂停/HTTP的数值切片通过：{result['overall_numerical_passed']}。默认未更换，通信根因和视觉验收保留。",'',
    '## 开发与原因','',
    '- 原出弯目标0.8、实际约0.59时仅选择0.1404m/s²；下一0.1s速度相对下发Twist残差RMS约0.0095m/s，支持主要瓶颈在决策而非该样本的指令响应。不能据此关闭历史通信问题。',
    '- 新增target_hold候选预测：初始加速度朝向目标时，预测到达目标后将加速度归零保持，首步输出与预测一致。保留权重、时域、转角候选和物理边界；不是连续优化全控制序列或执行器动态模型。',
    '- 瞬时转向target_hold版八场景6/8，左右重复峰值约0.171m，失败保留在exit-recovery-20261026-final；不能仅凭速度改善关闭问题。',
    '- 最终baseline-recovery-dynamic.json使用实际转角与1.01s指数响应预测，逐步平均转角推进车辆模型。ROS反馈缺失/非法拒绝，数学CLI明确不支持伪造实际反馈。旧constant默认、baseline-curve.json和瞬时实验配置均保留。',
    '- 相同历史状态的加速度预测成本对照保存在prediction-comparison.json，真实动态回归另存；动态首测与最终批次分别留证。','',
    '## 原0.8出弯对照与取舍','',
    '| 场景 | 出弯速度RMS m/s | 最大速度误差 m/s | 全程横向RMS m | 最大横向 m | 最大正超调 m |',
    '|---|---|---|---|---|---|']
for r in [reference]+[r for r in stage['results'] if '0.8' in r['case']]:
    p=r['phases']['after'];lines.append(f"| {r['case']}{' (旧)' if r is reference else ''} | {p['rms_mps']:.5f} | {p['max_abs_mps']:.5f} | {r['lateral_rms_m']:.5f} | {r['lateral_max_m']:.5f} | {r['metrics']['max_overshoot_m']:.5f} |")
lines += ['', '## 判定边界','',
    '- 原速度窗口、最少样本及0.15/0.20m/s门槛不变，横向0.06/0.15m、超调0.1m和80ms不放宽。当前批次所有实测和失败均保留。',
    '- 速度改善不能写成所有指标改善：瞬时版横向超限已记录；最终动态模式仍须披露停车超调和裕量，暂不提升为默认。',
    '- 旧实测对照来自历史冻结版本，不是同轮随机A/B；同状态算法对照及当前冻结批次分别支持原因和效果，不能推断长期可靠性。',
    '- 旧高速C、通信偶发根因、视觉待确认及实车范围仍开放；本轮不扩展C++迁移。','',
    '## 六方面评价','',
    '| 方面 | 结论 |','|---|---|',
    '| 通信有效性 | 本轮任务/HTTP正确传递，遗留待确认独立保留 |',
    '| 通信稳定性 | 正常往返沿用80ms；历史根因未关闭 |',
    '| 模块正确性 | target_hold、首步边界、实际转角动态预测、缺失反馈与CLI边界，完整源码测试见日志 |',
    '| 系统可行性 | 固定批次速度/横向/停车共同判断，不宣称裕量或所有工况全面改善 |',
    '| 基线可复测 | 计划、源码、配置与原始摘要冻结，左右/重复场景和旧默认分别验证 |',
    '| 通信安全性 | 真实暂停及非法输入保护；认证/加密/攻击测试未覆盖 |','',
    'ISSUE-042最新结论归KIL；操作见OPM。后续优先处理横向/停车裕量与实际转向响应，不直接提高限速或放宽阈值。']
(out/'review.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
print(json.dumps({k:result[k] for k in ('stage_passed','overall_numerical_passed','worst_lateral_rms_m','worst_lateral_max_m','worst_overshoot_m','worst_round_trip_s')}))
