"""Compact navigation form: explicit coordinates, one confirmation, no mode UI."""
from .trajectory_console import SCRIPT as TRACKING_SCRIPT

PANEL='''<div class="card"><h2>导航配置与预览</h2>
<div id="scene-slot"></div>
<div class="algorithm-grid">
<label>路径跟踪<select id="nav-controller"><option value="baseline">MPC · 有限控制集</option><option value="stanley">Stanley · 共用纵向模块</option></select></label>
<label>全局算法<select id="nav-global"><option value="astar">A*</option><option value="dijkstra">Dijkstra</option><option value="clearance_astar">净空 A*（栅格实验）</option></select></label>
<label>局部算法<select id="nav-local"><option value="hybrid_astar">Hybrid A*</option><option value="quintic_reference">五次曲线</option><option value="guided_hybrid_astar">引导约束 Hybrid A*（实验）</option><option value="curvature_hybrid_astar">渐变曲率（≤0.5m/s·实验）</option></select></label>
<label>避障策略<select id="nav-decision"><option value="static_detour">允许静态绕行</option><option value="conservative_stop">保守停止</option></select></label></div>
<div class="endpoint-heading"><h3>起终点</h3><div id="endpoint-tools"><button id="nav-current" class="secondary">使用车辆位置</button><button id="nav-example" class="secondary">场景默认起终点</button></div></div>
<div class="endpoint-grid"><strong>起点</strong><label>X / m<input id="nav-sx" type="number" step="any" value="0"></label><label>Y / m<input id="nav-sy" type="number" step="any" value="0"></label><label>朝向 / rad<input id="nav-yaw" type="number" step="any" value="0"></label>
<strong>终点</strong><label>X / m<input id="nav-gx" type="number" step="any" value="8"></label><label>Y / m<input id="nav-gy" type="number" step="any" value="3"></label><span></span></div>
<div class="action-row"><button id="nav-plan">确认配置并生成预览</button><button id="nav-start" disabled>下发并执行</button></div>
<p id="nav-dispatch" role="status">配置起终点后确认预览。</p>
<div class="preview-heading"><h3>路线预览</h3><label><input type="checkbox" id="nav-focus" checked>聚焦路线</label></div>
<canvas id="nav-map" width="700" height="300" aria-label="全局、局部与实际轨迹"></canvas><p id="tracking-status" class="muted" role="status"></p><p id="tracking-quality" class="muted" role="status"></p>
<details id="navigation-help"><summary>使用说明与高级选项</summary>
<p>坐标可直接编辑。“使用车辆位置”只填入当前实测位置，不会锁定输入。确认时若场景或起点不匹配，系统准备新P1实例，再生成预览；下发不重置。执行中请先取消并核验停稳。</p>
<p>蓝：全局；绿：局部；青：实测；红虚线：有风险的未执行基线。点击图设终点，Shift点击设起点。</p>
<label>地图模式<select id="nav-scope"><option value="runtime">当前仿真地图 · 可执行</option><option value="karlsruhe">Karlsruhe离线样例 · 仅预览</option></select></label>
<label class="check-line"><input id="nav-restart" type="checkbox">确认时重新开始仿真</label>
<div id="avoidance-decision" role="status"></div>
<p>静态障碍为已知场景配置，非实时感知；当前不提供完整交通规则或动态避障。</p>
<p>净空A*配合引导局部算法时，首条路线局部不可行会最多尝试一次全局替代路线；仍使用原参考范围和碰撞检查，不保证一定有路。</p>
<a href="https://github.com/fzi-forschungszentrum-informatik/Lanelet2" target="_blank" rel="noreferrer">地图来源与许可：Lanelet2 / FZI</a></details>
<p id="nav-task-note" hidden></p><pre id="nav-result" hidden></pre></div>'''

SCRIPT=r'''
let navigationSignature='',navigationTransform=null,navigationDirty=false,navigationPending=false;
let navigationRequestSignature='',navigationRequestKey='',navigationPreviousPlan=null,navigationMessage='',navigationWorldKey=null,navigationFailure=false;
function navigationArguments(){return {world:$('world').value,controller:$('nav-controller').value,start_mode:'custom',goal_mode:'custom',restart:$('nav-restart').checked,use_current_start:false,scope:$('nav-scope').value,start:['nav-sx','nav-sy','nav-yaw'].map(id=>Number($(id).value)),goal:['nav-gx','nav-gy'].map(id=>Number($(id).value)),selection:{global_planner:$('nav-global').value,local_planner:$('nav-local').value,decision:$('nav-decision').value}}}
function signature(){return JSON.stringify(navigationArguments())}
function displayCoordinate(value){return String(Number(Number(value).toFixed(4)))}
function invalidateNavigation(message='配置已修改，请确认预览。'){navigationSignature='';navigationDirty=true;navigationFailure=false;navigationMessage=message;renderNavigation(state)}
function maskNavigation(s,mode,message){navigationTransform=null;$('nav-start').disabled=true;$('nav-result').textContent=message;$('nav-dispatch').textContent=message;renderTracking({...s,tracking:{mode,global_path:[],local_path:[],actual_path:[],reference_path:[],vehicle:null}});$('tracking-status').hidden=true;}
function draftExamples(){const e=$('nav-scope').value==='karlsruhe'?state.navigation_examples?.karlsruhe:state.navigation_scene_examples?.[$('world').value];if(!e)return;['nav-sx','nav-sy','nav-yaw'].forEach((id,i)=>$(id).value=e.start[i]);['nav-gx','nav-gy'].forEach((id,i)=>$(id).value=e.goal[i]);}
function restoreConfirmedDraft(s){const n=s.navigation,c=n?.configuration;if(!c||s.busy||n.scope!=='runtime'||n.identity?.run_id!==s.identity?.run_id)return;$('world').value=c.resolved.world;$('nav-controller').value=c.resolved.controller||s.controller||'baseline';$('nav-restart').checked=c.requested.restart===true;['nav-sx','nav-sy','nav-yaw'].forEach((id,i)=>$(id).value=displayCoordinate(c.resolved.start[i]));['nav-gx','nav-gy'].forEach((id,i)=>$(id).value=c.resolved.goal[i]);for(const [id,key] of [['nav-global','global_planner'],['nav-local','local_planner'],['nav-decision','decision']])$(id).value=n.selection[key];navigationSignature=signature();}
function navigationLifecycle(s){
 const key=(s.identity?.run_id||'offline')+'|'+(s.world||'empty');
 if(navigationWorldKey!==key){if(navigationWorldKey===null){$('world').value=s.world||'empty';draftExamples();restoreConfirmedDraft(s);}else if(!navigationPending){navigationDirty=true;navigationSignature='';navigationMessage='实例已变化，请确认预览。'}navigationWorldKey=key;}
 if(navigationPending&&s.navigation_request_key===navigationRequestKey){
  if(s.navigation_state==='failed'){navigationPending=false;navigationDirty=true;navigationFailure=true;navigationMessage='准备或规划失败：'+(s.error||'未知错误');maskNavigation(s,'failed',navigationMessage);return true;}
  if(!s.busy&&s.navigation&&s.navigation.plan_id!==navigationPreviousPlan){navigationPending=false;navigationDirty=signature()!==navigationRequestSignature;navigationSignature=navigationDirty?'':navigationRequestSignature;navigationMessage='计算期间配置已修改，请重新确认。';}
 }
 if(navigationPending||s.navigation_state==='planning'){maskNavigation(s,'planning',s.phase==='CONFIGURATION_PREPARING_P1'?'正在准备P1场景与起点…':'正在确认配置并规划…');return true;}
 if(navigationDirty){maskNavigation(s,navigationFailure?'failed':'dirty',navigationMessage);return true;}
 if(s.navigation_state==='failed'){maskNavigation(s,'failed','准备或规划失败：'+(s.error||'未知错误'));return true;}
 if(s.navigation_state==='invalidated'){maskNavigation(s,'dirty','当前场景尚无计划，请确认预览。');return true;}
 return false;
}
function renderTaskBinding(s){$('nav-task-note').textContent=s.task?'历史任务及详细证据见“记录与保存位置”。':'';}
function renderNavigation(s){
 const city=$('nav-scope').value==='karlsruhe',n=s.navigation;
 $('nav-current').disabled=city||!s.observation_fresh||s.busy;
 $('nav-plan').disabled=s.busy||(!city&&!s.safe);
 $('nav-start').disabled=!s.navigation_dispatch?.ready||signature()!==navigationSignature;
 $('nav-dispatch').textContent=s.navigation_dispatch?.message||'请确认预览。';
 $('nav-dispatch').style.color=s.navigation_dispatch?.ready?'#166746':'#815d26';
 if(navigationLifecycle(s))return;
 $('nav-result').textContent=JSON.stringify(n||{},null,2);
 if(!s.busy&&n?.status==='found'&&signature()===navigationSignature)$('nav-dispatch').textContent=s.navigation_dispatch?.ready?'预览已就绪，可以下发执行。':(s.navigation_dispatch?.message||'预览已生成。');
 if(!s.busy&&n?.status==='found'&&n.selected_route_attempt>0&&signature()===navigationSignature)$('nav-dispatch').textContent+=' 首条路线局部不可行，已选择第'+(n.selected_route_attempt+1)+'条全局候选。';
 $('tracking-status').hidden=false;renderTracking(s);
 const names={NAVIGATION_PLAN_READY:'预览已就绪',NAVIGATION_NO_PATH_NO_MOTION:'未找到可执行路径',CONFIGURATION_PREPARING_P1:'正在准备仿真',CONFIGURATION_PLANNING:'正在规划',WAITING_ACTION:'车辆执行中',TASK_ENDED_P1_READY:'任务已结束 · P1待命'};
 if(names[s.phase])$('phase').textContent=names[s.phase];
 const obstacle=s.task?.obstacle_decision;
 if(s.tracking?.mode!=='preview'&&obstacle){$('nav-dispatch').textContent=obstacle.message;$('nav-dispatch').title=obstacle.reason;}
 else if(n?.obstacle_approach&&s.navigation_dispatch?.ready){$('nav-dispatch').textContent='安全接近段已就绪；驶至障碍前停车，读取激光后判断绕行或停止。';}
}
$('nav-example').onclick=()=>{draftExamples();invalidateNavigation()};
$('nav-current').onclick=()=>{const v=state.observation?.vehicle_state;if(state.observation_fresh&&v){['nav-sx','nav-sy','nav-yaw'].forEach((id,i)=>$(id).value=displayCoordinate(v[['x_m','y_m','yaw_rad'][i]]));invalidateNavigation()}};
$('nav-plan').onclick=async()=>{
 if(['nav-sx','nav-sy','nav-yaw','nav-gx','nav-gy'].some(id=>$(id).value.trim()===''||!Number.isFinite(Number($(id).value)))){invalidateNavigation('请完整填写有限数值的起终点坐标。');return;}
 const args=navigationArguments();navigationRequestSignature=signature();navigationRequestKey=crypto.randomUUID();navigationPreviousPlan=state.navigation?.plan_id;navigationPending=true;navigationDirty=false;navigationFailure=false;navigationSignature='';renderNavigation(state);
 const ok=await command('navigation_prepare',{...args,request_key:navigationRequestKey});if(!ok){navigationPending=false;navigationDirty=true;navigationFailure=true;navigationMessage='配置未受理：'+operationError;maskNavigation(state,'failed',navigationMessage)}
};
$('nav-start').onclick=()=>{if(signature()!==navigationSignature){invalidateNavigation();return}command('navigation_start',{plan_id:state.navigation?.plan_id})};
$('nav-map').onclick=e=>{if(!navigationTransform)return;const canvas=$('nav-map'),r=canvas.getBoundingClientRect(),x=(e.clientX-r.left)*canvas.width/r.width,y=(e.clientY-r.top)*canvas.height/r.height,{scale,minx,miny}=navigationTransform;$(e.shiftKey?'nav-sx':'nav-gx').value=((x-20)/scale+minx).toFixed(2);$(e.shiftKey?'nav-sy':'nav-gy').value=((canvas.height-20-y)/scale+miny).toFixed(2);invalidateNavigation()};
for(const id of ['world','nav-controller','nav-scope','nav-global','nav-local','nav-decision','nav-sx','nav-sy','nav-yaw','nav-gx','nav-gy','nav-restart']){const changed=()=>{if(['world','nav-scope'].includes(id))draftExamples();invalidateNavigation();};$(id).addEventListener('change',changed);if($(id).type==='number')$(id).addEventListener('input',changed);}
'''+TRACKING_SCRIPT
