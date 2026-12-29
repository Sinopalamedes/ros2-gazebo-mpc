"""Summarize fixed speed iteration, including failed curves; never rewrites runs."""
import json
import math
from pathlib import Path
import statistics
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
from vehicle_execution.control import Config,State
from vehicle_execution.control.mpc import control


def chain(directory):
    rows=[json.loads(line) for line in (directory/'trajectory.jsonl').read_text().splitlines()]
    samples=[]
    aligned=[]
    for index,row in enumerate(rows):
        d=row['diagnostic'];state=row['observation']['vehicle_state']
        if d.get('target_speed_mps')==1 and .15 < state['speed_mps'] < .7 and d.get('position_error_m',0)>1:
            samples.append(dict(sim_time_s=row['observation']['sim_time_s'],state=state,
                                diagnostic={k:d.get(k) for k in ('target_speed_mps','algorithm_acceleration_mps2',
                                    'applied_acceleration_mps2','command_linear_mps','supervisory_brake_override','candidate_costs')}))
        if index+1<len(rows) and 'command_linear_mps' in d:
            following=rows[index+1]
            delta=following['observation']['sim_time_s']-row['observation']['sim_time_s']
            if abs(delta-.1)<.02:
                aligned.append(following['observation']['vehicle_state']['speed_mps']-d['command_linear_mps'])
    return dict(samples=len(samples),zero_acceleration_samples=sum(s['diagnostic']['algorithm_acceleration_mps2']==0 for s in samples),
                representative=next((s for s in samples if s['diagnostic']['algorithm_acceleration_mps2']==0),None),
                aligned_command_response_samples=len(aligned),
                command_response_rms_mps=math.sqrt(statistics.mean(e*e for e in aligned)) if aligned else None,
                interpretation='Next 0.1s observation versus sent Twist; not a complete actuator identification')


def main():
    out=root/'reports/speed-tracking-iteration-20261026'
    destination=out/'review-summary.json'
    if destination.exists():raise SystemExit('refuse overwrite')
    stage=json.loads((root/'reports/speed-tracking-acceptance-20261026/summary.json').read_text())
    legacy=json.loads((root/'reports/speed-tracking-iteration-20261026-legacy/matrix.json').read_text())[0]
    corrected=[]
    for spacing in (.05,.1,.2,1.):
        path=[[i*spacing,0] for i in range(round(20/spacing)+1)]
        for speed in (0,.3,.6,1):
            a,d,diag=control(State(x_m=2,speed_mps=speed),path,0,Config(),reference_mode='arc_length')
            corrected.append(dict(spacing_m=spacing,actual_speed_mps=speed,acceleration_mps2=a,steer_rad=d))
    (out/'sampling-after.json').write_text(json.dumps(corrected,indent=2))
    normals=[r for r in stage['results'] if r['case'] not in stage['plan']['fault_cases']]
    faults=[r for r in stage['results'] if r['case'] in stage['plan']['fault_cases']]
    old_chain=chain(root/legacy['run_dir'])
    first_a=next(r for r in normals if r['case']=='1-A')
    candidate_chain=chain(root/first_a['run_dir'])
    real_faults={}
    for name in ('mpc_pause','bridge_pause'):
        path=root/f'reports/speed-tracking-iteration-20261026-{name}/report.json'
        real_faults[name]=json.loads(path.read_text()) if path.exists() else dict(passed=False,missing=True)
    legacy_final_path=root/'reports/speed-tracking-iteration-20261026-default/matrix.json'
    default=json.loads(legacy_final_path.read_text()) if legacy_final_path.exists() else []
    result=dict(completed=stage['completed'],strict_stage_passed=stage['passed'],
        normal_passed=sum(r['passed'] for r in normals),normal_total=len(normals),
        scenario_faults_passed=all(r['passed'] for r in faults),real_faults=real_faults,
        normal_results=normals,legacy_chain=old_chain,candidate_chain=candidate_chain,
        default_regression=default,default_changed=False,communication_root_closed=False,visual_verified=False,
        corrected_sampling=corrected,source_sha256=stage['plan']['source_sha256'])
    destination.write_text(json.dumps(result,indent=2))
    lines=['# 速度链路诊断与弧长参考切片','',
        '结论：参考索引压制加速的缺陷已取得数学与真实决策证据；显式弧长参考改善直线速度，但C曲线退化，严格阶段未通过，不替换默认。','',
        '| 场景 | 判断 | 横向RMS m | 终态切向偏差 m | 最大超调 m | 速度窗口RMS m/s |',
        '|---|---|---|---|---|---|']
    for r in normals:
        m=r.get('metrics',{});window=r.get('window') or {}
        lines.append(f"| {r['case']} | {'通过' if r['passed'] else '未通过'} | {r.get('lateral_rms_m')} | {m.get('terminal_signed_error_m')} | {m.get('max_overshoot_m')} | {window.get('rms_mps','不适用')} |")
    lines += ['', '## 证据与限制','',
        '- sampling-before/after比较同几何四种间距和四种实际速度；只改变参考模式，保持权重、候选和窗口。',
        '- legacy/matrix及本目录review-summary的legacy_chain保留目标、候选分项代价、算法/执行加速度和下发速度；响应按下一观测对齐。',
        '- 指定2～8m窗口选择全部样本，不按实际速度筛选；曲线不冒充该直线速度验收，启动/制动误差仍单列。',
        '- 初轮candidate/matrix保留C失败，最终固定回归仍保留全部反例；不是未参与开发的独立验收。',
        '- 默认legacy_index不变；可选C++保持旧算法，显式参考设置只允许Python，拒绝静默忽略。',
        '- 通信有效性/稳定性遗留及RViz视觉待确认仍开放；未执行网络信息安全专项。','',
        '## 六方面评价','',
        '| 方面 | 本轮结论 |','|---|---|',
        '| 通信有效性 | 受影响真实闭环有有效响应；既有遗留保留，不作全范围关闭 |',
        '| 通信稳定性 | 固定任务报告原80ms；不扩大定位、不声称历史根因解决 |',
        '| 模块正确性 | 插值、采样一致性、监督覆盖和在线目标测试；完整测试见本目录日志 |',
        '| 系统可行性 | 直线改善，C退化，严格阶段未通过，故障停车分别报告 |',
        '| 基线可复测 | 固定配置、源码摘要、完整批次与旧默认回归；不提升候选 |',
        '| 通信安全性 | 本轮故障保护回归；网络认证/加密/攻击测试未覆盖 |','',
        '复现命令及范围见docs/development/06_OPM.md。工具拒绝覆盖已有结果，新批次先明确输出目录，不删除旧证据。']
    (out/'review.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    print(json.dumps({k:result[k] for k in ('completed','strict_stage_passed','normal_passed','normal_total','scenario_faults_passed')}))


if __name__=='__main__':main()
