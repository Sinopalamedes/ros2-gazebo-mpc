"""Re-audit fixed raw runs after supervisory-sample exclusion; preserve originals."""
import hashlib
import json
from pathlib import Path
import sys

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'src'))
from vehicle_execution.control.longitudinal_metrics import summarize


def main():
    out = root/'reports/baseline-longitudinal-20261026'
    destination = out/'review-summary.json'
    if destination.exists():
        raise SystemExit('Refusing to overwrite review')
    original = json.loads((out/'summary.json').read_text())
    results = []
    evidence = {}
    for record in original['results']:
        run = root/record['run_dir']
        manifest = json.loads((run/'manifest.json').read_text())
        rows = [json.loads(line) for line in (run/'trajectory.jsonl').read_text().splitlines()]
        metrics = summarize(rows, manifest['reference_paths'][0], manifest['config'])
        gates = original['plan']['gates']
        checks = dict(record['checks'])
        checks.update({key: metrics[key] is not None and metrics[key] <= value
                       for key, value in gates.items() if key != 'cruise_min_samples'})
        checks['cruise_coverage'] = metrics['cruise_samples'] >= gates['cruise_min_samples']
        results.append(dict(case=record['case'], run_dir=record['run_dir'], metrics=metrics,
                            checks=checks, passed=all(checks.values()),
                            actual_max_speed_mps=max(r['observation']['vehicle_state']['speed_mps'] for r in rows)))
        for name in ('manifest.json', 'trajectory.jsonl', 'report.json'):
            file = run/name
            evidence[str(file.relative_to(root))] = hashlib.sha256(file.read_bytes()).hexdigest()
    metric_file = root/'src/vehicle_execution/control/longitudinal_metrics.py'
    result = dict(completed=original['completed'], passed=all(r['passed'] for r in results),
        results=results, plan=original['plan'], metric_sha256=hashlib.sha256(metric_file.read_bytes()).hexdigest(),
        raw_evidence_sha256=evidence,
        correction='Exclude supervisor braking inside arrival tolerance even if solver status remains successful; raw initial summary preserved',
        provenance='New offline metric revision on original six frozen runs; not a rerun of the current source tree',
        visual_verified=False, communication_issues_closed=False)
    destination.write_text(json.dumps(result, indent=2))
    lines = ['# 基线速度与停车补充验收', '',
        '固定A/B/C各2次已完成。扩展速度验收未通过；原有任务/横向/时序/停稳/清理及新增停车投影、超调检查均通过。', '',
        '| 场景 | 实际最高速度 m/s | 跟踪速度RMS m/s | 巡航样本 | 终态纵向偏差 m | 最大超调 m |',
        '|---|---|---|---|---|---|']
    for record in results:
        m = record['metrics']
        lines.append(f"| {record['case']} | {record['actual_max_speed_mps']:.4f} | {m['speed_rms_mps']:.4f} | {m['cruise_samples']} | {m['terminal_signed_error_m']:.4f} | {m['max_overshoot_m']:.4f} |")
    lines += ['', '速度目标从同版本baseline公式重建，非时间化轨迹或在线目标日志。启动样本保留，进入到达容差后的监督制动排除；巡航不足不能填写误差为0或判为通过。终点偏差负值表示未到达终点切平面，仍可能满足二维到达容差。', '',
        '首次summary.json保留，含监督制动样本；本review-summary.json按修正口径独立重算。未改控制律或门槛，未重跑物理场景，保存原始数据摘要及新指标源码摘要。', '',
        'ISSUE-036保留速度跟踪缺口。通信有效性/稳定性遗留按用户要求待后续确认，不由本批关闭；RViz视觉验收仍待用户确认。', '',
        '复跑：WSL项目根目录 python3 scripts/accept_baseline_longitudinal.py。脚本拒绝覆盖已有目录；新一轮先明确新输出目录并冻结配置，不能删除旧证据或反复运行至通过。']
    (out/'review.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')
    print(json.dumps(dict(completed=result['completed'], passed=result['passed'], cases=len(results))))


if __name__ == '__main__':
    main()
