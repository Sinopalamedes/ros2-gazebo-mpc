"""Review frozen curve development and preserved failures, without rerunning motion."""
import hashlib
import json
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
from vehicle_execution.control.longitudinal_metrics import summarize


def main():
    out=root/'reports/curve-control-20261026'
    destination=out/'review-summary.json'
    if destination.exists():raise SystemExit('refuse overwrite')
    stage=json.loads((root/'reports/curve-control-20261026-final-recheck/summary.json').read_text())
    default=json.loads((root/'reports/curve-control-20261026-default/matrix.json').read_text())
    expected=stage['plan']['controller_settings']
    default_results=[]
    hashes={}
    for item in default:
        run=root/item['run_dir'];m=json.loads((run/'manifest.json').read_text());r=item['report']
        rows=[json.loads(line) for line in (run/'trajectory.jsonl').read_text().splitlines()]
        longitudinal=summarize(rows,m['reference_paths'][0],m['config'])
        checks=dict(execution=item['exit_code']==0 and r['status']['state']=='succeeded',stop=r['stop_verified'],
            lateral=r['lateral_rms_m']<=.06 and r['max_cross_track_error_m']<=.15,timing=r['max_control_round_trip_s']<.08,
            unchanged=m['controller_settings']=={},source=m['source_sha256']==stage['plan']['source_sha256'],
            parking=longitudinal['terminal_abs_error_m']<=.2 and longitudinal['max_overshoot_m']<=.1,
            cleanup=not json.loads((Path(m['runtime_dir'])/'cleanup.json').read_text())['remaining_pids'])
        default_results.append(dict(case=item['case'],run_dir=item['run_dir'],checks=checks,passed=all(checks.values())))
    faults={}
    for name in ('mpc_pause','bridge_pause'):
        r=json.loads((root/f'reports/curve-control-20261026-{name}/report.json').read_text())
        m=json.loads((root/r['run_dir']/'manifest.json').read_text())
        checks=dict(probe=r['passed'] and r['probe_thread_joined'] and not r['probe_thread_errors'],
                    source=m['source_sha256']==stage['plan']['source_sha256'],settings=m['controller_settings']==expected,
                    cleanup=not json.loads((Path(m['runtime_dir'])/'cleanup.json').read_text())['remaining_pids'])
        faults[name]=dict(checks=checks,passed=all(checks.values()),run_dir=r['run_dir'],
                         independent_speed_mps=r.get('independent_speed_while_bridge_paused'))
    normals=[r for r in stage['results'] if r['case'] not in stage['plan']['fault_cases']]
    maximum=max(r['timing']['max_s'] for r in normals)
    for item in stage['results']+default_results+list(faults.values()):
        run=root/item['run_dir']
        for name in ('manifest.json','trajectory.jsonl','report.json'):
            file=run/name;hashes[str(file.relative_to(root))]=hashlib.sha256(file.read_bytes()).hexdigest()
    review=dict(completed=stage['completed'],stage_passed=stage['passed'],
        overall_numerical_passed=stage['passed'] and all(r['passed'] for r in default_results) and all(r['passed'] for r in faults.values()),
        normal_tasks=len(normals),abnormal_tasks=len(stage['results'])-len(normals),normal_results=normals,
        default_results=default_results,real_faults=faults,maximum_normal_round_trip_s=maximum,
        maximum_lateral_rms_m=max(r['lateral_rms_m'] for r in normals),maximum_lateral_error_m=max(r['lateral_max_m'] for r in normals),
        default_changed=False,full_speed_C_verified=False,communication_root_closed=False,visual_verified=False,
        source_sha256=stage['plan']['source_sha256'],evidence_sha256=hashes)
    destination.write_text(json.dumps(review,indent=2))
    lines=['# 曲线速度参考与低速候选开发','',
        f"固定17项回归通过：{stage['passed']}；含默认及真实暂停的数值切片通过：{review['overall_numerical_passed']}。默认未更换，1m/s的C、视觉与通信遗留未关闭。",'',
        '## 实际开发','',
        '- 新增control/speed_reference.py：前方三点曲率、响应/制动预视、基于转向响应的局部速度目标。输入仍为上层提供的几何路径。',
        '- mpc.py将新速度上限用于参考及代价，并增加预测窗口接近目标的有界加速度候选；仅新配置启用，原模式语义保留。',
        '- accept_speed_tracking.py支持显式计划/配置/目录和扩展曲线；修复命令行对象被任务参数覆盖，补命令构造回归。','',
        '## 结果','',
        '| 场景 | 通过 | 横向RMS m | 最大横向 m | 速度窗口RMS m/s | 终态切向偏差 m |',
        '|---|---|---|---|---|---|']
    for r in normals:
        lines.append(f"| {r['case']} | {r['passed']} | {r['lateral_rms_m']:.5f} | {r['lateral_max_m']:.5f} | {r['window']['rms_mps']:.5f} | {r['metrics']['terminal_signed_error_m']:.5f} |")
    lines += ['', '## 失败与边界','',
        '- response-before.json保留先前C转角滞后测量；按实际转角解释横摆率优于直接按指令解释，不等于穷尽根因。',
        '- curve-control-20261026-first/matrix.json保留C低目标下原地NO_PROGRESS；ISSUE-038修复后另存second和固定批次，未覆盖。',
        '- curve-control-20261026-final仅落盘计划后脚本报错，未启动物理任务；修复后在final-recheck运行相同计划，见ISSUE-039。',
        '- 原arc_length高速C失败仍在speed-tracking-acceptance-20261026，不能被本模式低速通过改写。B约0.718m/s、C约0.297m/s为主动参考上限；代价是弯道速度/任务时间，非1m/s全工况修复。',
        '- 速度窗口预先固定、不按实际速度筛选；全程启动/制动误差另存metrics；轨迹、停车及80ms门槛不放宽。',
        '- 扩展曲线为本轮开发回归，不代表全新环境、开放道路或实车验收。无有效视觉确认，不称演示全面验收。','',
        '## 六方面判断','',
        '| 方面 | 判断 |','|---|---|',
        '| 通信有效性 | 受影响闭环请求有效，实际暂停验证分别记录；旧遗留保留 |',
        '| 通信稳定性 | 报告本轮80ms检查；历史偶发根因未关闭 |',
        '| 模块正确性 | 曲率、镜像/采样一致、预视、低速起步、设置边界与命令构造回归；完整日志见本目录 |',
        '| 系统可行性 | 以固定17项数值结果为准；仅本速度调度模式和场景，不外推高速C |',
        '| 基线可复测 | 冻结源码/配置、失败保留、原始摘要、默认A/B/C及清理检查 |',
        '| 通信安全性 | 真实暂停与异常停车；网络认证、加密、攻击测试未验证 |','',
        '运行说明见docs/development/06_OPM.md。本报告只读原始证据，不启动运动；保留历史，拒绝覆盖。']
    (out/'review.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    print(json.dumps({k:review[k] for k in ('completed','stage_passed','overall_numerical_passed','maximum_lateral_rms_m','maximum_normal_round_trip_s')}))


if __name__=='__main__':main()
