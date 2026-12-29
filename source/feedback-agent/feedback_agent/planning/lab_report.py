"""Self-contained read-only report; never submits a vehicle command."""
import json


def write_report(output, summary):
    inputs={};paths={}
    for row in summary['runs']:
        key=str(row['case_index'])
        if key not in inputs:
            document=json.loads((output/row['input_file']).read_text(encoding='utf-8'))
            inputs[key]={k:document[k] for k in ('map','start_pose','goal_xy_m','selection','family','seed')}
        result=json.loads((output/row['result_file']).read_text(encoding='utf-8')).get('result') or {}
        paths[row['result_file']]=dict(global_path=result.get('global_plan',{}).get('poses',[]),
                                      local_path=(result.get('local_plan') or {}).get('poses',[]))
    data=json.dumps(dict(summary=summary,inputs=inputs,paths=paths),ensure_ascii=False).replace('<','\\u003c')
    html='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>P2 可重复规划实验</title><style>body{font:15px/1.5 system-ui;margin:20px;color:#163c35;background:#edf3f0}main{max-width:1400px;margin:auto}section{background:white;padding:16px;border-radius:10px;margin:12px 0}select,button{padding:8px;margin:5px}canvas{width:100%;height:480px;background:#f7faf8}pre{white-space:pre-wrap;overflow-wrap:anywhere}table{border-collapse:collapse;width:100%}td,th{padding:7px;border-bottom:1px solid #ddd;text-align:left}a{color:#087452}.bad{color:#a34324}</style>
<main><h1>P2 可重复规划实验</h1><p>离线二维已知静态地图；不控制车辆，不代表 Gazebo、感知或学习验收。</p>
<section><div id="summary"></div><label>场景 <select id="family"><option value="">全部</option></select></label><label>算法 <select id="algorithm"><option value="">全部</option></select></label><label>结果 <select id="status"><option value="">全部</option><option>found</option><option>not_found</option><option>error</option></select></label><select id="case"></select><button id="previous">上一个</button><button id="next">下一个</button></section>
<section><strong>蓝：全局点路径；绿：车辆局部候选；橙：占用；S/G：实际输入起终点</strong><canvas id="map" width="1200" height="480"></canvas><p id="label"></p><a id="input">输入快照</a> · <a id="result">完整结果</a><pre id="metrics"></pre></section>
<section><h2>分组结果</h2><p>未找到包括策略拒绝、无拓扑路径和有限搜索失败，不能混为碰撞或算法成功率。</p><table><thead><tr><th>场景</th><th>局部算法</th><th>找到/次数</th><th>未找到原因</th></tr></thead><tbody id="groups"></tbody></table></section></main><script>
const data=DATA,$=id=>document.getElementById(id),rows=data.summary.runs;let selected=[];
for(const [id,values] of [['family',new Set(rows.map(r=>r.family))],['algorithm',new Set(rows.map(r=>r.selection.local_planner))]])for(const value of values){const o=document.createElement('option');o.value=value;o.textContent=value;$(id).append(o)}
$('summary').textContent=`${rows.length} 次；有效候选 ${data.summary.found}；未找到/错误 ${data.summary.failures}；安全检查 ${data.summary.safety_passed}。重复结果不一致 ${data.summary.comparisons.filter(x=>!x.identical_outcome).length} 组。`;
function filter(){selected=rows.filter(r=>(!$('family').value||r.family===$('family').value)&&(!$('algorithm').value||r.selection.local_planner===$('algorithm').value)&&(!$('status').value||r.status===$('status').value));$('case').replaceChildren();selected.forEach((r,i)=>{const o=document.createElement('option');o.value=i;o.textContent=`${r.family} / seed ${r.seed} / ${r.selection.global_planner} / ${r.selection.local_planner} / ${r.selection.decision} / repeat ${r.repeat}`;$('case').append(o)});draw()}
function draw(){const c=$('map'),ctx=c.getContext('2d');ctx.clearRect(0,0,c.width,c.height);const row=selected[Number($('case').value)];if(!row)return;const doc=data.inputs[row.case_index],g=doc.map,paths=data.paths[row.result_file],res=g.resolution_m,[ox,oy]=g.origin_xy_m,w=g.cells[0].length*res,h=g.cells.length*res,scale=Math.min((c.width-40)/w,(c.height-40)/h),x=v=>20+(v-ox)*scale,y=v=>c.height-20-(v-oy)*scale;
ctx.fillStyle='#d48943';g.cells.forEach((line,j)=>line.forEach((v,i)=>{if(v!==0)ctx.fillRect(x(ox+i*res),y(oy+(j+1)*res),res*scale+.2,res*scale+.2)}));for(const [p,color] of [[paths.global_path,'#397fca'],[paths.local_path,'#07946b']]){ctx.beginPath();p.forEach((v,i)=>i?ctx.lineTo(x(v[0]),y(v[1])):ctx.moveTo(x(v[0]),y(v[1])));ctx.strokeStyle=color;ctx.lineWidth=3;ctx.stroke()}ctx.fillStyle='#123c35';ctx.font='16px system-ui';for(const [p,t] of [[doc.start_pose,'S'],[doc.goal_xy_m,'G']]){ctx.beginPath();ctx.arc(x(p[0]),y(p[1]),4,0,Math.PI*2);ctx.fill();ctx.fillText(t,x(p[0])+6,y(p[1])-6)}
$('label').textContent=`${row.status} · ${row.reason} · 输入 ${row.input_sha256}`;$('input').href=row.input_file;$('result').href=row.result_file;$('metrics').textContent=JSON.stringify({elapsed_s:row.elapsed_s,geometry_valid:row.geometry_valid,...row.metrics},null,2)}
for(const id of ['family','algorithm','status'])$(id).onchange=filter;$('case').onchange=draw;for(const [id,delta] of [['previous',-1],['next',1]])$(id).onclick=()=>{$('case').selectedIndex=Math.max(0,Math.min(selected.length-1,$('case').selectedIndex+delta));draw()};
const groups=new Map();for(const r of rows){const key=r.family+'|'+r.selection.local_planner;if(!groups.has(key))groups.set(key,{family:r.family,algorithm:r.selection.local_planner,count:0,found:0,reasons:{}});const g=groups.get(key);g.count++;if(r.status==='found')g.found++;else g.reasons[r.reason]=(g.reasons[r.reason]||0)+1}for(const g of groups.values()){const tr=document.createElement('tr');for(const value of [g.family,g.algorithm,`${g.found}/${g.count}`,JSON.stringify(g.reasons)]){const td=document.createElement('td');td.textContent=value;tr.append(td)}$('groups').append(tr)}filter();
</script></html>'''.replace('DATA',data,1)
    (output/'report.html').write_text(html,encoding='utf-8')
