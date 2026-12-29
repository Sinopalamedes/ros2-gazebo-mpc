"""Review task-speed development with explicit CLI-only source provenance."""
import hashlib
import json
from pathlib import Path
import zipfile

root=Path(__file__).resolve().parents[1]
out=root/'reports/desired-speed-20261026'
destination=out/'review-summary.json'
if destination.exists():raise SystemExit('refuse overwrite')
stage=json.loads((root/'reports/desired-speed-20261026-final/summary.json').read_text())
before=json.loads((out/'source-before-cli.json').read_text(encoding='utf-8-sig'))
package=root/'src/vehicle_execution';current={};full=hashlib.sha256();old=hashlib.sha256()
with zipfile.ZipFile(out/'integration-source-before-cli.zip') as archive:
    name=next(n for n in archive.namelist() if n.replace('\\','/').endswith('vehicle_execution/__main__.py'))
    old_cli=archive.read(name)
for file in sorted(package.rglob('*.py')):
    relative=file.relative_to(package).as_posix();data=file.read_bytes();current[relative]=hashlib.sha256(data).hexdigest()
    full.update(relative.encode());full.update(data)
    old.update(relative.encode());old.update(old_cli if relative=='__main__.py' else data)
changed=sorted(k for k in set(before)|set(current) if before.get(k)!=current.get(k))
provenance=dict(changed_since_six_case_batch=changed,only_cli_changed=changed==['__main__.py'],
    batch_source_sha256=stage['plan']['source_sha256'],reconstructed_batch_hash=old.hexdigest(),current_source_sha256=full.hexdigest())
provenance['verified']=provenance['only_cli_changed'] and old.hexdigest()==stage['plan']['source_sha256']
default=json.loads((root/'reports/desired-speed-20261026-default/matrix.json').read_text())
qp=json.loads((root/'reports/desired-speed-20261026-qp/matrix.json').read_text())
compatibility=[];evidence={}
for item in default+qp:
    run=root/item['run_dir'];manifest=json.loads((run/'manifest.json').read_text());report=item['report']
    checks=dict(execution=item['exit_code']==0 and report['status']['state']=='succeeded',stopped=report['stop_verified'],
        lateral=report['lateral_rms_m']<=.06 and report['max_cross_track_error_m']<=.15,timing=report['max_control_round_trip_s']<.08,
        no_task_speed=manifest['reference_desired_speeds_mps']==[None],source=manifest['source_sha256']==full.hexdigest(),
        cleanup=not json.loads((Path(manifest['runtime_dir'])/'cleanup.json').read_text())['remaining_pids'])
    compatibility.append(dict(case=item['case'],controller=manifest['controller_backend'],run_dir=item['run_dir'],checks=checks,passed=all(checks.values())))
faults={}
for name in ('mpc_pause','bridge_pause'):
    report=json.loads((root/f'reports/desired-speed-20261026-{name}/report.json').read_text())
    manifest=json.loads((root/report['run_dir']/'manifest.json').read_text())
    faults[name]=dict(passed=report['passed'] and report['probe_thread_joined'] and not report['probe_thread_errors']
        and manifest['source_sha256']==full.hexdigest() and not json.loads((Path(manifest['runtime_dir'])/'cleanup.json').read_text())['remaining_pids'],
        run_dir=report['run_dir'],independent_speed_mps=report.get('independent_speed_while_bridge_paused'))
api=json.loads((root/'reports/desired-speed-20261026-api-recheck/report.json').read_text())
interface=all(all(r['checks'][k] for k in ('execution','global_limit','task_metadata','online_task_speed')) for r in stage['results'])
for item in stage['results']+compatibility+list(faults.values())+[api]:
    run=root/item['run_dir']
    for name in ('manifest.json','trajectory.jsonl','report.json'):
        file=run/name;evidence[str(file.relative_to(root))]=hashlib.sha256(file.read_bytes()).hexdigest()
result=dict(completed=stage['completed'],strict_stage_passed=stage['passed'],interface_verified=interface and api['passed']
    and api['source_sha256']==full.hexdigest() and provenance['verified'],normal_passed=sum(r['passed'] for r in stage['results']),normal_total=len(stage['results']),
    normal_results=stage['results'],api=dict(passed=api['passed'],checks=len(api['checks']),computed_samples=api['computed_samples'],run_dir=api['run_dir']),
    compatibility=compatibility,compatibility_passed=all(r['passed'] for r in compatibility),real_faults=faults,source_provenance=provenance,
    default_changed=False,communication_root_closed=False,visual_verified=False,evidence_sha256=evidence)
destination.write_text(json.dumps(result,indent=2))
lines=['# 任务期望速度接口与直线入弯出弯开发','',
    f"接口与真实HTTP验证：{result['interface_verified']}；固定速度质量回归：{result['normal_passed']}/{result['normal_total']}，严格阶段通过：{result['strict_stage_passed']}。",'',
    '新增desired_speed_mps从HTTP/任务或路线元数据贯穿ROS Client/Node和Python baseline，独立于全局max_speed；幂等、重试、manifest、数学CLI重跑保留速度。QP/原生任务入口拒绝新字段，旧调用不变。','',
    '| 场景 | 通过 | 横向RMS m | 最大横向 m | 终态切向偏差 m |', '|---|---|---|---|---|']
for record in stage['results']:
    lines.append(f"| {record['case']} | {record['passed']} | {record['lateral_rms_m']:.5f} | {record['lateral_max_m']:.5f} | {record['metrics']['terminal_signed_error_m']:.5f} |")
lines += ['', '## 分段速度','', '| 场景/窗口 | 目标均速 m/s | 实际均速 m/s | 速度RMS m/s | 最大误差 m/s |', '|---|---|---|---|---|']
for record in stage['results']:
    for name,phase in record.get('phases',{}).items():
        lines.append(f"| {record['case']}/{name} | {phase['mean_target_mps']:.4f} | {phase['mean_actual_mps']:.4f} | {phase['rms_mps']:.4f} | {phase['max_abs_mps']:.4f} |")
lines += ['', '## 问题与证据边界','',
    '- ISSUE-040：独立任务速度接口验证，未提供仍旧策略，1.5请求受全局1m/s约束；不承诺实际速度无瞬态误差。',
    '- ISSUE-041：数学CLI先失败后修复，cli-before/after日志保留。六次ROS批次使用CLI修正前快照，随后只有__main__.py变化；逐文件和聚合摘要核验控制/ROS代码完全一致，最终源码测试、默认、暂停、HTTP/旧QP使用修正后快照。不是把两版本结果冒充同一次全量运行。',
    '- ISSUE-042：0.8m/s混合路线出弯目标恢复但实际均速约0.616、RMS约0.187/最大0.216m/s，未过原0.15/0.2门槛；不调参、不放宽阈值。',
    '- ISSUE-043：HTTP探针最初误把主动SIGINT的130退出判为失败；api原目录保留，api-recheck记录受控信号/退出码并同时检查停稳及清理，强制终止仍失败。',
    '- 0.5左右混合路线通过；该结论不外推到所有期望速度、曲率、执行器或实车。接口和速度质量分别判断。',
    '- 暂停故障使用旧省略速度请求；显式速度的HTTP拒绝/幂等/冲突和成功动作单独验证。未验证直接向原生ROS节点注入新字段。',
    '- 通信历史根因、视觉验收和P2新字段联调仍未完成；网络信息安全专项未覆盖。','',
    '## 六方面评价','',
    '| 方面 | 结论 |','|---|---|',
    '| 通信有效性 | 真实HTTP至ROS计算速度字段一致，遗留待确认不由此关闭 |',
    '| 通信稳定性 | 本轮原80ms检查；历史偶发根因仍开放 |',
    '| 模块正确性 | 值域、幂等、重试、限速原因、消息传递、CLI run/rerun及完整测试 |',
    '| 系统可行性 | 六任务到达/横向/停车通过，速度质量5/6；0.8出弯不足 |',
    '| 基线可复测 | 双源码快照差异可核验，旧默认/旧QP、记录及CLI重跑分别验证 |',
    '| 通信安全性 | 非法速度拒绝、旧暂停保护；认证/加密/攻击未专项验证 |','',
    '运行与API样例见docs/development/06_OPM.md。报告只读原始证据，不启动运动，拒绝覆盖。']
(out/'review.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
print(json.dumps({k:result[k] for k in ('interface_verified','strict_stage_passed','normal_passed','normal_total','compatibility_passed')}))
