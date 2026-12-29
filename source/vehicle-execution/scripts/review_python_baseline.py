"""Export numeric baseline evidence without substituting it for RViz visual acceptance."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from audit_control_run import distribution

root=Path(__file__).resolve().parents[1];out=root/'reports/python-baseline-20261026'
if (out/'review-summary.json').exists():raise SystemExit('Refusing to overwrite baseline review')
baseline=json.loads((out/'summary.json').read_text());transport=json.loads((root/'reports/transport-confirm-20261026/summary.json').read_text())
isolated=json.loads((root/'reports/transport-confirm-20261026/isolated-summary.json').read_text())
faults={name:json.loads((root/f'reports/python-baseline-20261026-{name}-recheck/report.json').read_text()) for name in ('mpc_pause','bridge_pause','bad_result','duplicate_observation')}
visual=json.loads((out/'rviz-capture.json').read_text());fig,axes=plt.subplots(2,2,figsize=(12,9))
all_times=[]
for target,axis in zip(('A','B','C'),axes.flat):
    tasks=[r for r in baseline['results'] if r['target']==target]
    for index,task in enumerate(tasks):
        run=root/task['run_dir'];manifest=json.loads((run/'manifest.json').read_text())
        path=manifest['reference_paths'][0];rows=[json.loads(s) for s in (run/'trajectory.jsonl').read_text().splitlines()]
        states=[r['observation']['vehicle_state'] for r in rows]
        if index==0:
            axis.plot(*zip(*path),color='green',linewidth=2,label='Reference')
            axis.scatter(*path[-1],color='darkorange',s=45,label='Goal',zorder=5)
        axis.plot([s['x_m'] for s in states],[s['y_m'] for s in states],color='teal',alpha=.55,label='Actual (4 starts)' if index==0 else None)
        all_times.extend(r['diagnostic']['control_round_trip_s'] for r in rows if 'control_round_trip_s' in r['diagnostic'])
    axis.set(title=f'Target {target}: 4 cold starts',xlabel='x / m',ylabel='y / m');axis.axis('equal');axis.grid(alpha=.25);axis.legend(fontsize=8)
axis=axes[1,1];axis.plot([t*1000 for t in all_times],linewidth=.6,color='navy')
axis.axhline(80,color='red',linestyle='--',label='Unchanged 80 ms budget');axis.set_yscale('log')
axis.set(title='All recorded control round trips',xlabel='Sample index',ylabel='Round trip / ms');axis.grid(alpha=.25);axis.legend(fontsize=8)
fig.suptitle('Python baseline: measured trajectories and timing',fontsize=14)
fig.text(.5,.015,'Numeric evidence only. RViz visual acceptance is recorded separately; historical jitter root cause remains open.',ha='center',fontsize=9)
fig.tight_layout(rect=(0,.035,1,.96));fig.savefig(out/'baseline-review.png',dpi=150);plt.close(fig)
fault_passed=all(v['passed'] and v['probe_thread_joined'] and not v['probe_thread_errors'] for v in faults.values())
result=dict(numerical_baseline_verified=baseline['completed'] and baseline['passed'],faults_verified=fault_passed,
    effective_transport_comparison_passed=transport['passed'],isolated_requests_verified=isolated['passed'],
    visual_verified=visual['visual_verified'],ready_for_demonstration=baseline['passed'] and fault_passed and visual['visual_verified'],
    historical_timing_root_cause_closed=False,cold_starts=len(baseline['results']),isolated_requests=isolated['requests'],
    normal_max_rms_m=max(r['rms_m'] for r in baseline['results']),normal_max_error_m=max(r['lateral_max_m'] for r in baseline['results']),
    round_trip=distribution(all_times),fault_results={k:{f:v.get(f) for f in ('passed','probe_thread_joined','probe_thread_errors','independent_speed_while_bridge_paused')} for k,v in faults.items()},
    scope=baseline['plan'])
(out/'review-summary.json').write_text(json.dumps(result,indent=2))
review=f'''# Python基线确认

数值基线确认：**{result['numerical_baseline_verified']}**；四项故障保护与探针退出：**{fault_passed}**。
RViz视觉确认：**{visual['visual_verified']}**，自动捕获失败，当前等待用户直接确认。历史偶发时序根因仍开放。

- 固定Python baseline、Python节点/核心/保护、默认传输、max_speed=1.0m/s；A/B/C各4次，共12次冷启动通过。
- 最大横向RMS {result['normal_max_rms_m']:.5f}m，最大横向误差{result['normal_max_error_m']:.5f}m；门槛仍为0.06/0.15m。
- {len(all_times)}个控制往返样本，P95 {result['round_trip']['p95_s']*1000:.3f}ms，最大{result['round_trip']['max_s']*1000:.3f}ms；预算仍80ms。
- 有效默认/UDP各12任务通过；四组独立ROS共2000请求通过，没有证据支持更换默认或修改控制算法。
- 首次故障探针有后台线程退出异常，原报告保留；修复后四分支均重测，线程正常退出且异常为空。

## 演示入口

在WSL项目根目录执行：

```bash
ROS_DOMAIN_ID=75 bash scripts/run_python_baseline.sh --rviz --target C
```

本次RViz实例保留供用户确认；关闭窗口后启动器清理实例。空白截图标记为无效，不能作为画面验收通过证据。
baseline-review.png是原始轨迹/时序的独立数值审查图，不替代RViz画面确认。

## 验证边界

上述结论仅覆盖当前环境与所列名义路线，不包含较大初始偏差、所有QP配置、硬实时或实车。
ISSUE-029历史长延迟本轮未复现，不能据此宣布根因已消除；ISSUE-032配置失效已修复。
'''
(out/'review.md').write_text(review,encoding='utf-8')
print(json.dumps({k:v for k,v in result.items() if k not in ('scope','fault_results')}))
