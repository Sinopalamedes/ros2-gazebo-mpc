"""Project 01 console presentation aligned with the project 02 dashboard."""
from pathlib import Path
import re


STATS = '''<section class="console-stats" id="console-stats" aria-label="运行指标">
<div class="console-stat"><small>实测速度</small><strong id="console-speed">—</strong></div>
<div class="console-stat"><small>控制台采样横向 RMS</small><strong id="console-rms">—</strong></div>
<div class="console-stat"><small>控制台采样最大偏差</small><strong id="console-max">—</strong></div>
<div class="console-stat"><small>终点距离 / 停稳核验</small><strong id="console-goal">—</strong></div></section>'''

DIAGNOSTICS = '''<section class="card diagnostic-panel" id="diagnostic-view">
<div class="preview-heading"><h3>运行诊断曲线</h3><select id="diagnostic-metric" aria-label="诊断指标">
<option value="speed">实测速度 / m/s</option><option value="lateral">采样横向误差 / m</option>
<option value="heading">采样航向误差 / rad</option></select></div>
<div class="diagnostic-stage"><canvas id="diagnostic-chart" aria-label="本轮控制台采样诊断曲线"></canvas></div>
<p class="muted" id="diagnostic-status" role="status">等待本轮有效观测</p>
<p class="muted">横轴为仿真时间 / s。曲线来自控制台观测采样，完整控制报告见任务记录。</p></section>'''

STYLE = r'''
html body{height:auto;min-height:100vh;overflow:auto;background:#f1f5f6;color:#173b40;font-size:14px}
header{background:#123c40;padding:14px 22px}header h1{font-size:20px}header p{color:#bcd8d7}
body:not(.view-focus) main{display:block;width:100%;max-width:1500px;margin:auto;padding:12px}
.top-controls{height:auto!important;max-height:none!important;grid-template-columns:minmax(0,1fr);gap:10px}
.top-controls>.card{height:auto;overflow:visible;border-color:#dce6e7;box-shadow:none;padding:12px 16px}
.top-controls>.card:first-child{grid-template-columns:minmax(210px,1fr) minmax(360px,1.6fr);gap:8px 14px}
.top-controls .control-title{grid-column:1/-1}.top-controls .control-title h2{font-size:14px}
.top-controls .endpoint-grid{grid-column:1/-1}.top-controls #navigation-help{grid-column:1/-1}
.maintenance-drawer{background:#fff;border:1px solid #dce6e7;border-radius:9px;margin-top:8px;padding:8px 14px}
.maintenance-drawer summary{font-size:13px}.maintenance-drawer .card{border:0;padding:10px 0;box-shadow:none}
#top-resize,#split-route-rv,#split-rv-gz{display:none}
body:not(.view-focus) .views-grid{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr)!important;
 grid-template-areas:"camera camera" "stats stats" "path diagnostic" "rviz rviz";gap:12px;margin-top:12px;min-height:0}
#gazebo-view{grid-area:camera}#console-stats{grid-area:stats}#route-view{grid-area:path}
#diagnostic-view{grid-area:diagnostic}#rviz-view{grid-area:rviz}
.frame,.card{border-color:#dce6e7;border-radius:12px;box-shadow:none}.frame-head,.preview-heading{padding:10px 14px}
body:not(.view-focus) #gazebo-view .view-stage{flex:none;height:min(48vh,480px);min-height:250px;background:#172e34}
body:not(.view-focus) #route-view .view-stage{flex:none;height:320px}
body:not(.view-focus) #rviz-view .view-stage{flex:none;height:360px}
#console-stats{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:8px}
.console-stat{background:#fff;border:1px solid #dce6e7;border-radius:9px;padding:11px 14px;min-width:0}
.console-stat small{display:block;color:#657f82;font-size:11px}.console-stat strong{font-size:20px;font-weight:600}
.diagnostic-panel{padding:0}.diagnostic-panel .preview-heading{margin:0;border:0;border-bottom:1px solid #e6eded}
.diagnostic-panel select{width:auto;max-width:60%;font-size:12px;padding:5px}
.diagnostic-stage{height:300px}.diagnostic-stage canvas{width:100%;height:100%;background:#fff;border-radius:0}
.diagnostic-panel p,.route-panel>p{font-size:12px;margin:7px 14px}.view-tools button{color:#18484d}
.header-actions button{color:#18484d}button{background:#14796e;border-color:#14796e}.secondary{background:#fff;color:#18484d}
body.view-focus{height:100dvh;overflow:hidden}body.view-focus .views-grid{display:flex!important;min-height:0}
body.view-focus #console-stats,body.view-focus #diagnostic-view{display:none}
body.view-focus .view-stage{flex:1;height:auto;min-height:0}
@media(max-width:800px){body:not(.view-focus) .views-grid{grid-template-columns:minmax(0,1fr)!important;
 grid-template-areas:"camera" "stats" "path" "diagnostic" "rviz"}#console-stats{grid-template-columns:repeat(2,minmax(0,1fr))}
 .top-controls>.card:first-child{display:block}.top-controls .algorithm-grid{margin-top:10px}.top-controls .endpoint-grid{display:grid}
 header{padding:12px;flex-wrap:wrap}.header-actions{flex-wrap:wrap}.console-stat strong{font-size:17px}}
'''

SCRIPT = r'''
(() => {
 const toolbar=document.querySelector('.top-controls>.card:first-child');
 toolbar.classList.add('console-toolbar');
 const settings=$('console-settings'),settingsBody=$('console-settings-body');
 settingsBody.append(toolbar.querySelector('.control-title'),toolbar.querySelector('.endpoint-grid'),$('navigation-help'));
 const algorithms=toolbar.querySelector('.algorithm-grid');
 algorithms.replaceWith(...algorithms.children);
 toolbar.append($('nav-plan'),$('nav-start'),$('cancel'),settings);
 const results=document.createElement('a');results.href='/report';results.target='_blank';results.rel='noopener';
 results.textContent='查看任务结果';toolbar.append(results);
 toolbar.querySelector('.action-row')?.remove();
 const management=$('process-manager');$('console-management-body').append(management);
 toolbar.append($('console-management'));
 toolbar.append($('nav-dispatch'));
 $('nav-plan').textContent='确认并预览';
 const tabs=Array.from(document.querySelectorAll('#simulation-tabs [role=tab]'));
 function selectTab(tab){
  tabs.forEach(item=>{const selected=item===tab;item.setAttribute('aria-selected',String(selected));
   item.tabIndex=selected?0:-1;$(item.getAttribute('aria-controls')).hidden=!selected;});
  window.dispatchEvent(new Event('resize'));
 }
 tabs.forEach((tab,index)=>{tab.onclick=()=>selectTab(tab);tab.onkeydown=event=>{
  if(!['ArrowLeft','ArrowRight','Home','End'].includes(event.key))return;
  event.preventDefault();const target=event.key==='Home'?tabs[0]:event.key==='End'?tabs.at(-1):tabs[(index+1)%tabs.length];
  selectTab(target);target.focus();
 };});selectTab(tabs[0]);
 [settings,$('console-management')].forEach(drawer=>drawer.addEventListener('toggle',()=>{
  if(drawer.open)[settings,$('console-management')].filter(other=>other!==drawer).forEach(other=>other.open=false);
 }));
 document.addEventListener('keydown',event=>{if(event.key==='Escape'){settings.open=false;$('console-management').open=false;}});
 const samples={key:null,rows:[],lastId:null};
 const number=(value,digits=2)=>typeof value==='number'&&Number.isFinite(value)?value.toFixed(digits):'—';
 function drawDiagnostics(){
  const canvas=$('diagnostic-chart'),box=canvas.getBoundingClientRect(),scale=devicePixelRatio||1;
  canvas.width=Math.max(1,Math.round(box.width*scale));canvas.height=Math.max(1,Math.round(box.height*scale));
  const ctx=canvas.getContext('2d');ctx.scale(scale,scale);const w=box.width,h=box.height;
  ctx.fillStyle='#fff';ctx.fillRect(0,0,w,h);ctx.font='12px system-ui';ctx.fillStyle='#657f82';
  const field=$('diagnostic-metric').value,rows=samples.rows,valid=rows.filter(r=>Number.isFinite(r[field]));
  if(!valid.length){ctx.fillText('等待本轮有效观测',24,40);return;}
  const minTime=rows[0].time,maxTime=Math.max(minTime+.1,rows.at(-1).time);
  const values=valid.map(r=>r[field]);let lo=Math.min(0,...values),hi=Math.max(0,...values);
  if(hi-lo<.01){lo-=.05;hi+=.05;}const padding=(hi-lo)*.1;lo-=padding;hi+=padding;
  const x=t=>48+(w-64)*(t-minTime)/(maxTime-minTime),y=v=>h-30-(h-48)*(v-lo)/(hi-lo);
  ctx.strokeStyle='#dce6e7';ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(48,15);ctx.lineTo(48,h-30);ctx.lineTo(w-16,h-30);ctx.stroke();
  ctx.fillText(number(hi),4,22);ctx.fillText(number(lo),4,h-30);
  ctx.fillText(number(minTime,1),48,h-8);ctx.fillText(number(maxTime,1),Math.max(48,w-55),h-8);
  ctx.strokeStyle='#14796e';ctx.lineWidth=2;ctx.beginPath();let started=false;
  rows.forEach(r=>{if(!Number.isFinite(r[field])){started=false;return;}if(started)ctx.lineTo(x(r.time),y(r[field]));else ctx.moveTo(x(r.time),y(r[field]));started=true;});ctx.stroke();
 }
 const previousRender=renderNavigation;
 renderNavigation=function(s){
  previousRender(s);SmallCarTelemetry.append(samples,s);
  const view=s.tracking||{},task=s.task||{},q=view.tracking_quality;
  $('simulation-model').textContent=s.vehicle_profile==='limo-harmonic'?'LIMO · 阿克曼 · 0.2 m 轴距':s.vehicle_profile||'车型未连接';
  const vehicle=s.observation_fresh?s.observation?.vehicle_state:view.vehicle_kind==='historical'?view.vehicle:null;
  $('console-speed').textContent=number(vehicle?.speed_mps,3)+(vehicle?' m/s':'');
  $('console-rms').textContent=number(q?.rms_m===null?null:q?.rms_m*100)+' cm';
  $('console-max').textContent=number(q?.max_m===null?null:q?.max_m*100)+' cm';
  const goal=view.goal_xy_m,position=view.vehicle;
  const distance=goal&&position?Math.hypot(position.x_m-goal[0],position.y_m-goal[1]):null;
  const stop=task.stop_verified===true?'已停稳':task.stop_verified===false?'未核验':'待核验';
  $('console-goal').textContent=number(distance===null?null:distance*100)+' cm / '+stop;
  $('diagnostic-status').textContent=(view.vehicle_live?'实时观测':view.vehicle_kind==='historical'?'历史结果':'观测未就绪或已过期')+
   ' · 控制台采样 '+samples.rows.length+' 点';
  drawDiagnostics();
 };
 $('diagnostic-metric').onchange=drawDiagnostics;
 new ResizeObserver(drawDiagnostics).observe($('diagnostic-chart'));
})();
'''

SINGLE_PAGE_STYLE = r'''
html{height:100%;overflow:hidden}
html body{height:100dvh;min-height:0;overflow:hidden;display:flex;flex-direction:column;font-size:14px}
header{flex:none;padding:9px 16px}header h1{font-size:20px}.header-actions{display:none}
body:not(.view-focus) main{display:flex;flex:1;flex-direction:column;min-height:0;width:100%;max-width:none;padding:8px;gap:8px}
.top-controls{display:block!important;flex:none;height:auto!important;max-height:none!important;position:relative;z-index:5}
.top-controls>.card.console-toolbar{display:flex!important;align-items:center;flex-wrap:wrap;gap:8px 12px;padding:10px 14px;overflow:visible;height:auto}
.console-toolbar>label{display:flex!important;align-items:center;gap:6px;white-space:nowrap;font-size:13px;margin:0}
.console-toolbar>.scene-row{grid-template-columns:none}.console-toolbar label select{display:inline-block;width:auto;max-width:210px;margin:0;font-size:13px;padding:7px}
.console-toolbar>button{font-size:13px;padding:7px 10px}.console-toolbar>a{font-size:13px}
.console-toolbar #world{max-width:135px}.console-toolbar #nav-global{max-width:85px}
.console-toolbar #nav-local{max-width:110px}.console-toolbar #nav-decision{max-width:105px}
.console-toolbar>button,.console-toolbar>a{font-size:12px}.console-toolbar label select{font-size:12px}
.top-controls>.card.console-toolbar{gap:6px 8px}.console-toolbar>label{font-size:12px}
.console-toolbar #nav-dispatch{flex:1 0 100%;margin:0;font-size:11px;min-height:16px;text-align:right;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.console-toolbar .console-drawer{margin:0;padding:0;border:0;position:static}
.console-drawer>summary{border:1px solid #bdcfd0;border-radius:7px;padding:6px 10px;font-size:12px;color:#18484d}
.console-drawer>div{position:absolute;top:100%;right:0;width:min(680px,calc(100vw - 16px));max-height:65dvh;overflow:auto;background:#fff;border:1px solid #bdcfd0;border-radius:10px;padding:16px;box-shadow:0 12px 30px #123c4026;z-index:10}
#console-settings-body .endpoint-grid{grid-template-columns:32px repeat(3,minmax(0,1fr));margin-top:12px}
#console-settings-body .endpoint-grid>span{display:block}#console-settings-body .endpoint-grid strong{padding-top:16px}
#console-settings-body .control-title h2{font-size:14px}#console-management-body .process-manager{padding:0}
body:not(.view-focus) .views-grid{flex:1;min-height:0;margin:0;display:grid!important;gap:8px;
 grid-template-columns:minmax(0,1fr) minmax(0,1fr)!important;
 grid-template-rows:minmax(0,1.55fr) 60px minmax(0,1fr);grid-template-areas:"camera camera" "stats stats" "path diagnostic"}
#simulation-view{grid-area:camera;min-height:0;display:flex;flex-direction:column;overflow:hidden;background:#fff;border:1px solid #dce6e7;border-radius:12px}
#simulation-tabs{display:flex;align-items:center;gap:6px;padding:5px 10px;flex:none;border-bottom:1px solid #e6eded}
#simulation-tabs button{background:#fff;color:#617d80;border-color:transparent;padding:4px 12px;font-size:13px}
#simulation-tabs button[aria-selected=true]{background:#14796e;color:#fff;border-color:#14796e}
#simulation-model{margin-left:auto;color:#657f82;font-size:11px}
#simulation-view>.frame{flex:1;min-height:0;border:0;border-radius:0;display:flex;flex-direction:column}
#simulation-view>.frame[hidden]{display:none!important}
#gz-stage img,#rv-stage img{object-fit:cover}
body:not(.view-focus) #simulation-view .view-stage{height:auto;min-height:0;flex:1}
#simulation-view .frame-head{padding:3px 10px;min-height:26px}#simulation-view .frame-head strong{display:none}
#console-stats{min-height:0;gap:8px;grid-template-columns:repeat(4,minmax(0,1fr))}
.console-stat{padding:6px 12px;display:flex;flex-direction:column;justify-content:center}.console-stat strong{font-size:20px;white-space:nowrap}
#route-view,#diagnostic-view{min-height:0;overflow:hidden;display:flex;flex-direction:column;padding:0}
body:not(.view-focus) #route-view .view-stage,.diagnostic-stage{flex:1;min-height:0;height:auto}
.route-panel .preview-heading,.diagnostic-panel .preview-heading{padding:5px 10px;min-height:34px;flex:none}
.diagnostic-panel p,.route-panel>p{font-size:11px;line-height:1.3;margin:3px 10px;flex:none;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
#error{flex:none;margin:0;font-size:12px;max-height:32px;overflow:auto}
body.view-focus #simulation-view{flex:1;display:flex;min-height:0}body.view-focus #simulation-tabs{display:none}
body.view-focus #simulation-view:has(.focused){display:flex}body.view-focus #simulation-view:not(:has(.focused)){display:none}
@media(max-height:760px){header{padding:5px 12px}header h1{font-size:17px}.console-toolbar #nav-dispatch{font-size:10px}
 .top-controls>.card.console-toolbar{padding:6px 10px;gap:5px 8px}.console-stat strong{font-size:17px}
 body:not(.view-focus) .views-grid{grid-template-rows:minmax(0,1.25fr) 48px minmax(0,1fr)}}
@media(max-width:800px){header{flex-wrap:nowrap}header h1{font-size:15px}header p{font-size:10px}
 .console-toolbar>label{font-size:11px}.console-toolbar label select{max-width:135px;font-size:11px;padding:4px}
 .console-toolbar>button{font-size:11px;padding:5px}.console-stat{padding:4px}.console-stat strong{font-size:12px}
 .console-stat small{font-size:9px}#console-stats{grid-template-columns:repeat(4,minmax(0,1fr))}
 body:not(.view-focus) .views-grid{grid-template-columns:minmax(0,1fr) minmax(0,1fr)!important;grid-template-areas:"camera camera" "stats stats" "path diagnostic"}
 .frame-head>span{font-size:10px}.diagnostic-panel select{max-width:55%;font-size:10px}.route-panel h3,.diagnostic-panel h3{font-size:11px}}
'''


def standard_layout(html):
    """Retain existing IDs and handlers while changing presentation hierarchy."""
    start = html.index('<div class="views-grid" id="views-grid">')
    end = html.index('<div hidden id="legacy-widgets">', start)
    views = html[start:end]
    panels = {}
    for name in ('gazebo', 'route', 'rviz'):
        panels[name] = re.search(r'<section\b[^>]*id="' + name + r'-view".*?</section>', views, re.S).group()
    splitters = ''.join(re.findall(r'<div id="split-[^"]+".*?</div>', views, re.S))
    tabs = ('<section id="simulation-view"><div id="simulation-tabs" role="tablist" aria-label="演示画面">'
            '<button type="button" id="gazebo-tab" role="tab" aria-selected="true" aria-controls="gazebo-view">Gazebo</button>'
            '<button type="button" id="rviz-tab" role="tab" aria-selected="false" aria-controls="rviz-view" tabindex="-1">RViz</button>'
            '<span id="simulation-model"></span></div>')
    panels['gazebo'] = panels['gazebo'].replace('id="gazebo-view"', 'id="gazebo-view" role="tabpanel" aria-labelledby="gazebo-tab"')
    panels['rviz'] = panels['rviz'].replace('id="rviz-view"', 'id="rviz-view" role="tabpanel" aria-labelledby="rviz-tab" hidden')
    replacement = ('<div class="views-grid" id="views-grid">' + tabs + panels['gazebo'] + panels['rviz'] + '</section>' + STATS +
                   panels['route'] + DIAGNOSTICS + splitters + '</div>')
    html = html[:start] + replacement + html[end:]
    html = html.replace('P2 导航控制台', '项目01 · 自动驾驶小车联调控制台')
    html = html.replace('配置 → 预览 → 执行', 'ROS 2 · Gazebo · MPC / Nav2待集成')
    html = html.replace('>取消任务</button>', '>取消并核验停稳</button>')
    drawers = ('<details class="console-drawer" id="console-settings"><summary>起终点与设置</summary><div id="console-settings-body"></div></details>'
               '<details class="console-drawer" id="console-management"><summary>运行管理</summary><div id="console-management-body"></div></details>')
    html = html.replace('<div hidden id="legacy-widgets">', drawers + '<div hidden id="legacy-widgets">', 1)
    html = html.replace('</style>', STYLE + SINGLE_PAGE_STYLE + '</style>', 1)
    telemetry = Path(__file__).with_name('small_car_telemetry.js').read_text(encoding='utf-8')
    return html.replace('poll();frames();</script>', telemetry + SCRIPT + '\npoll();frames();</script>', 1)
