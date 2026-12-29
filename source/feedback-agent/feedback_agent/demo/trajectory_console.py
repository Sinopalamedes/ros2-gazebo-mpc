"""Unified world-frame plot, independent of Gazebo/RViz window images."""
SCRIPT = r'''
function paintTracking(canvas,v,showRoad=true){
 const c=canvas.getContext('2d'),w=canvas.width,h=canvas.height;c.clearRect(0,0,w,h);
 if(canvas.id==='nav-map'&&window.onRoutePaint)window.onRoutePaint(v,showRoad);
 const global=v.planned_path||v.local_path||[],local=v.local_path||[],actual=v.actual_path||[],reference=v.reference_path||[];
 const roads=showRoad?(v.road_lanes||[]):[];
 const car=v.vehicle?[v.vehicle.x_m,v.vehicle.y_m]:null;
 const points=[...global,...local,...reference,...actual,...roads.flatMap(l=>[...l.left,...l.right]),v.start_pose,v.goal_xy_m,car].filter(p=>p?.length>=2&&Number.isFinite(p[0])&&Number.isFinite(p[1]));
 if(!points.length)return null;
 const minx=Math.min(...points.map(p=>p[0]))-1,miny=Math.min(...points.map(p=>p[1]))-1;
 const maxx=Math.max(...points.map(p=>p[0]))+1,maxy=Math.max(...points.map(p=>p[1]))+1;
 const view=canvas.id==='nav-map'&&window.routeViewportTransform?window.routeViewportTransform(canvas,v,{minx,miny,maxx,maxy}):null;
 const scale=view?view.scale:Math.min((w-40)/(maxx-minx),(h-40)/(maxy-miny)),xy=view?view.xy:p=>[20+(p[0]-minx)*scale,h-20-(p[1]-miny)*scale];
 function line(rows,color,width,dash=[]){if(!rows.length)return;c.beginPath();c.lineWidth=width;c.strokeStyle=color;c.setLineDash(dash);rows.forEach((p,i)=>i?c.lineTo(...xy(p)):c.moveTo(...xy(p)));c.stroke();c.setLineDash([])}
 for(const l of roads){line(l.left,'#b5b5a3',1.5);line(l.right,'#b5b5a3',1.5)}
 for(const o of v.known_obstacles||[]){const [x,y]=o.center_xy_m,[bw,bh]=o.size_xyz_m,[px,py]=xy([x-bw/2,y+bh/2]);c.fillStyle='#da8540';c.fillRect(px,py,bw*scale,bh*scale)}
 line(global,'#447ec2',4);line(reference,'#9ca99e',2,[5,4]);
 if(v.avoidance?.nominal_check&&v.avoidance.nominal_check.status!=='valid')line(v.avoidance.nominal_reference||[],'#c85d5d',2,[6,4]);
 line(local,'#16945d',3);line(actual,'#00aeca',3);
 for(const [i,p] of (v.waypoints||[]).entries()){const [x,y]=xy(p);c.beginPath();c.arc(x,y,5,0,7);c.fillStyle='white';c.fill();c.strokeStyle='#325c80';c.stroke();c.fillStyle='#264a65';c.fillText(String(i+1),x+7,y-6)}
 for(const [p,label] of [[v.start_pose,'S'],[v.goal_xy_m,'G']]){if(!p)continue;const [x,y]=xy(p);c.fillStyle='#294f4a';c.fillText(label,x+8,y+13)}
 if(car){const [x,y]=xy(car);c.save();c.translate(x,y);c.rotate(-v.vehicle.yaw_rad);c.beginPath();c.moveTo(11,0);c.lineTo(-7,-6);c.lineTo(-7,6);c.closePath();c.fillStyle=v.vehicle_live?'#e6a31a':'#7b8588';c.fill();c.strokeStyle='#294b49';c.stroke();c.restore();c.fillStyle='#294b49';c.fillText(v.vehicle_kind==='live'?'车辆':v.vehicle_kind==='historical'?'历史终态':'最后位置 · 已过期',x+13,y+14)}
 return {scale,minx:view?view.minx:minx,miny:view?view.miny:miny};
}
function renderTracking(s){
 const v=s.tracking||{mode:'empty'},canvas=$('nav-map');navigationTransform=paintTracking(canvas,v,$('nav-focus').checked);
 const a=v.avoidance,decisions={DETOUR_STATIC_OBSTACLE:'绕行静态障碍：采用道路内通过检查的新路径',STOP_BLOCKED_NOMINAL:'停止 / 不下发：基线参考受阻，当前选择保守策略',STOP_NO_VALID_LOCAL_PATH:'停止 / 不下发：没有找到通过检查的局部路径',FOLLOW_ROAD_REFERENCE:'沿当前通过检查的道路参考行驶'};
 decisions.APPROACH_OBSTACLE='沿已检查安全段接近障碍，停车后读取激光并决策';
 $('avoidance-decision').textContent=a?`${v.mode==='history'?'历史':'当前'}二维静态决策：${decisions[a.selected]||a.selected}。障碍 ${a.obstacle_count} 个；基线检查 ${a.nominal_check?.reason||'不适用'}；局部 ${a.local_reason}。来源：已知同源静态场景，非传感器识别。`:'二维静态避障：该记录暂无决策证据';
 $('avoidance-decision').dataset.selected=a?.selected||'';
 const segment=v.active_segment,labels={preview:'未下发预览',execution:'当前任务执行',history:'历史结果',empty:'暂无轨迹'};
 const freshness=v.vehicle_kind==='live'?'实时观察':v.vehicle_kind==='historical'?'历史终态，非实时':v.vehicle_kind==='stale'?'观察过期，保留最后位置':'当前位置未知';
 const segmentText=segment?` · 当前段 ${segment.index}/${segment.count} · ${segment.status} · action ${(segment.action_id||'未受理').slice(0,12)}`:'';
 $('tracking-status').textContent=(labels[v.mode]||v.mode)+segmentText+' · '+freshness+' · 蓝：可执行规划 · 绿：已受理参考 · 青：实测';
 $('tracking-status').style.color=v.vehicle_kind==='stale'?'#ad3c26':'#28584d';
 const q=v.tracking_quality,qualityLabels={unavailable:'暂无质量证据',collecting:'采集中',exceeded:'已观测超标',passed:'采样指标通过',failed:'采样指标未通过',incomplete:'执行未完成，质量未核验',insufficient:'采样证据不足'};
 const qualityContext=v.mode==='history'?'历史':v.vehicle_live?'实时':'最后记录';
 $('tracking-quality').textContent=q?`${qualityContext}采样质量：${qualityLabels[q.status]||q.status} · RMS ${q.rms_m===null?'—':(q.rms_m*100).toFixed(2)+' cm'} / 最大 ${q.max_m===null?'—':(q.max_m*100).toFixed(2)+' cm'} · ${q.samples}样本（非P1完整控制报告）`:'采样质量：暂无绑定动作证据';
 $('tracking-quality').style.color=q?.observed_limit_exceeded?'#ad3c26':'#28584d';$('tracking-quality').dataset.status=q?.status||'unavailable';
 canvas.dataset.mode=v.mode;canvas.dataset.segment=String(segment?.index||0);canvas.dataset.localRevision=segment?.revision||'';
 canvas.dataset.actualPoints=String(v.actual_path?.length||0);canvas.dataset.localPoints=String(v.local_path?.length||0);canvas.dataset.vehicleKind=v.vehicle_kind||'unknown';
}
function drawTaskOverview(task,s){
 const active=s.tracking?.task_id===task?.task_id?s.tracking:null;
 let v=active||{global_path:[],local_path:[],reference_path:task?.reference||[],actual_path:task?.trajectory||[],known_obstacles:task?.known_obstacles||[]};
 if(s.plans&&s.phase.includes('CANDIDATE')){const selected=s.plans.candidates.find(c=>c.id===$('candidate').value);v={reference_path:selected?.poses||[],known_obstacles:s.known_obstacles}}
 paintTracking($('map'),v);
}
'''
