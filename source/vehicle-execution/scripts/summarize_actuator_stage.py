"""Aggregate stage evidence without converting failed comparisons into passes."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import numpy as np

root=Path(__file__).resolve().parents[1]


def read(path):return json.loads((root/path).read_text())


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',required=True);a=parser.parse_args()
    out=root/'reports'/a.output;out.mkdir(parents=True,exist_ok=False)
    acceptance=read('reports/actuator-acceptance-20261026-v1/summary.json')
    jobs=read('reports/actuator-stage-20261026/jobs.json')
    matrices={}
    for mode in ('baseline','four','five'):
        matrices[mode]=read(f'reports/actuator-regression-20261026-{mode}/matrix.json')
    normal=[]
    for mode,rows in matrices.items():
        for result in rows:
            if not result['case'].startswith('normal_') or not result.get('run_dir'):continue
            run=root/result['run_dir'];rr=[json.loads(s) for s in (run/'trajectory.jsonl').read_text().splitlines()]
            cfg=read(str(Path(result['run_dir'])/'manifest.json'))['config']
            rms=result['report']['lateral_rms_m'];mx=result['report']['max_cross_track_error_m']
            normal.append(dict(controller=mode,case=result['case'],rms_m=rms,max_m=mx,
                quality_passed=rms<=.06 and mx<=.15,
                round_trip_s=[r['diagnostic']['control_round_trip_s'] for r in rr if 'control_round_trip_s' in r['diagnostic']]))
    response=read('reports/steering-characterization-20261026/model-fit/response.json')
    timing={}
    for mode in matrices:
        samples=[s for r in normal if r['controller']==mode for s in r['round_trip_s']]
        timing[mode]=dict(samples=len(samples),p95_ms=float(np.percentile(samples,95)*1000),max_ms=max(samples)*1000)
    low=read('reports/actuator-mpc-20261026-h25-low/summary.json')
    high=read('reports/actuator-mpc-20261026-h25-high/summary.json')
    summary=dict(passed=acceptance['passed'] and all(j['exit_code']==0 for j in jobs),
        source_sha256=acceptance['source_sha256'],acceptance=acceptance,jobs=jobs,
        original_normal_quality=normal,normal_timing=timing,joint_response=response,
        low_offset=[dict(case=r['case'],rms_m=r['audit']['lateral_rms_m'],quality=r['quality_passed']) for r in low],
        known_high_speed_failures=[dict(case=r['case'],rms_m=r['audit']['lateral_rms_m'],quality=r['quality_passed']) for r in high],
        scope='Finite development acceptance, no real vehicle, no hard real time; defaults unchanged')
    # Do not call the complete stage passed if existing normal quality regressed.
    summary['passed'] &= all(r['quality_passed'] for r in normal)
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    text='# Actual steering feedback and MPC stage review\n\n'
    text+=f"Stage passed: **{summary['passed']}**. Independent acceptance: {acceptance['case_count']} runs. Source: `{summary['source_sha256']}`.\n\n"
    text+='| Mode | Samples | Round-trip P95 ms | Max ms |\n|---|---:|---:|---:|\n'
    for mode,t in timing.items():text+=f"| {mode} | {t['samples']} | {t['p95_ms']:.3f} | {t['max_ms']:.3f} |\n"
    text+='\nJoint response: tau='+str(round(response['tau_s'],2))+'s, trained on .3m/s; validation .6m/s RMS='+str(response['validation_result']['joint_model_rms_rad'])+' rad.\n'
    text+='\nKnown limit: .6m/s, .25m offset recovery RMS exceeds .11m in both directions; reaching/stopping is not tracking acceptance. Low-speed .25m recovery passes, but no uniform superiority over four-state controller. Defaults remain unchanged.\n'
    text+='\nIndependent acceptance frozen at speeds .3/.45m/s, offsets +/-.18m and mirrored radius4m curves, two repeats per controller. See raw acceptance plan/results and all failed candidates.\n'
    (out/'review.md').write_text(text)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(13,8))
    names=list(dict.fromkeys(r['case'] for r in acceptance['results']))
    for offset,mode,color in [(-.18,'four-state','tab:blue'),(.18,'actuator','tab:orange')]:
        vals=[np.mean([r['lateral_rms_m'] for r in acceptance['results'] if r['case']==name and r['controller']==mode]) for name in names]
        axes[0,0].bar(np.arange(len(names))+offset,vals,.35,label=mode,color=color)
    axes[0,0].set_xticks(np.arange(len(names)),names,rotation=20,fontsize=7);axes[0,0].set_ylabel('Lateral RMS m');axes[0,0].legend()
    axes[0,0].set_title('Independent acceptance: both repeats averaged')
    for mode in ('four-state','actuator'):
        selected=[r for r in acceptance['results'] if r['controller']==mode and r['case']=='curve_1'][0]
        rows=[json.loads(s) for s in (root/selected['run_dir']/'trajectory.jsonl').read_text().splitlines()]
        axes[0,1].plot([r['observation']['vehicle_state']['x_m'] for r in rows],[r['observation']['vehicle_state']['y_m'] for r in rows],label=mode)
    plan=read('configs/actuator-acceptance.json');points=next(c['points'] for c in plan['cases'] if c['name']=='curve_1')
    axes[0,1].plot(*zip(*points),'k--',label='reference');axes[0,1].axis('equal');axes[0,1].legend();axes[0,1].set_title('Measured curved trajectory')
    axes[1,0].bar(list(timing),[t['p95_ms'] for t in timing.values()],label='P95');axes[1,0].scatter(list(timing),[t['max_ms'] for t in timing.values()],color='r',label='Max')
    axes[1,0].axhline(80,color='k',ls='--',label='Budget');axes[1,0].set_ylabel('ms');axes[1,0].legend();axes[1,0].set_title('Original normal-run timing')
    vals=[r['rms_m'] for r in summary['low_offset']+summary['known_high_speed_failures']]
    axes[1,1].bar(['.3 left','.3 right','.6 left','.6 right'],vals,color=['g','g','r','r']);axes[1,1].axhline(.11,color='k',ls='--',label='Gate .11m')
    axes[1,1].set_ylabel('Lateral RMS m');axes[1,1].set_title('Known .25m offset limits remain visible');axes[1,1].legend()
    for ax in axes.flat:ax.grid(alpha=.2)
    fig.tight_layout();fig.savefig(out/'stage-review.png',dpi=150);plt.close(fig)
    for name in ['unit-tests-linux-final.txt','unit-tests-windows-final.txt']:
        shutil.copy2(root/'reports/steering-characterization-20261026'/name,out/name)
    print(json.dumps(dict(passed=summary['passed'],timing=timing)))


if __name__=='__main__':main()
