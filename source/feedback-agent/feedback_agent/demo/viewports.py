"""Local presentation cameras and resizable workspace; no provider commands."""
import re


def tools(key,follow=False):
    return ('<div class="view-tools"><span id="'+key+'-level">100%</span>'
            +''.join('<button type="button" id="'+key+'-'+action+'" title="'+title+'" aria-label="'+key+' '+title+'">'+text+'</button>'
                     for action,text,title in [('zoom-out','−','缩小'),('zoom-in','+','放大'),('reset','适应','复位视图'),('maximize','单窗','单窗放大或还原')])
            +('<button type="button" id="route-follow" aria-pressed="false" title="只跟随当前有效车辆观察">跟随</button>' if follow else '')+'</div>')


def enhance_workspace(html):
    endpoint=re.search(r'<div class="endpoint-heading"><h3>起终点</h3>(<div id="endpoint-tools">.*?</div>)</div>',html)
    if endpoint:
        html=html.replace(endpoint.group(),'')
        html=html.replace('<h2>导航参数</h2>','<div class="control-title"><h2>导航参数</h2>'+endpoint[1]+'</div>',1)
    html=html.replace('</header>','<div class="header-actions"><button id="toggle-controls" type="button">收起设置</button><button id="reset-layout" type="button">布局复位</button><button id="quick-cancel" type="button" disabled>取消任务</button></div></header>',1)
    html=html.replace('<div class="views-grid" id="views-grid">','<div id="top-resize" class="workspace-splitter horizontal" role="separator" aria-orientation="horizontal" tabindex="0" aria-label="调整设置区高度，双击复位"></div><div class="views-grid" id="views-grid">')
    html=html.replace('<section class="frame" id="rviz-view">','<div id="split-route-rv" class="workspace-splitter vertical" role="separator" aria-orientation="vertical" tabindex="0" aria-label="调整路线与RViz宽度"></div><section class="frame" id="rviz-view">')
    html=html.replace('<section class="frame" id="gazebo-view">','<div id="split-rv-gz" class="workspace-splitter vertical" role="separator" aria-orientation="vertical" tabindex="0" aria-label="调整RViz与Gazebo宽度"></div><section class="frame" id="gazebo-view">')
    html=html.replace('<label><input type="checkbox" id="nav-focus" checked>聚焦路线</label>','')
    html=html.replace('<div class="preview-heading"><h3>路线预览</h3>','<div class="preview-heading"><h3>路线预览</h3>'+tools('route',True))
    html=html.replace('<canvas id="nav-map"','<div class="view-stage" id="route-stage"><canvas id="nav-map"',1)
    html=html.replace('</canvas><p id="tracking-status"','</canvas></div><p id="tracking-status"',1)
    for key,title in [('rv','RViz'),('gz','Gazebo')]:
        html=html.replace('<strong>'+title+'</strong><span id="'+key+'-label">','<strong>'+title+'</strong>'+tools(key)+'<span id="'+key+'-label">',1)
        html=html.replace('<a href="/frame/'+('rviz' if key=='rv' else 'gazebo')+'" target="_blank" rel="noopener" title="打开原始画面"><img id="'+key+'"',
                          '<div class="view-stage" id="'+key+'-stage"><img id="'+key+'"',1)
        html=html.replace('alt="'+title+'实时画面"></a>','alt="'+title+'实时画面"></div>',1)
    html=html.replace('<summary>使用说明与高级选项</summary>','<summary>使用说明与高级选项</summary><p>滚轮缩放、拖动平移，各窗独立；单窗可还原。RViz/Gazebo是实时截图缩放，不改变原生相机。拖动分隔条调大小，双击分隔条复位。</p><label><input type="checkbox" id="nav-focus" checked>显示道路边界</label>',1)
    html=html.replace('</style>',STYLE+'</style>',1)
    return html.replace('poll();frames();</script>',SCRIPT+'\npoll();frames();</script>',1)


STYLE=r'''
@media(min-width:801px){html{height:100%}body{height:100dvh;overflow:hidden;display:flex;flex-direction:column}header{flex:none;padding:7px 12px;gap:12px}header h1{font-size:18px}header p{font-size:11px}main{flex:1;min-height:0;display:flex;flex-direction:column;padding:8px;gap:0}.top-controls{flex:none;align-items:stretch;gap:8px;max-height:55vh;height:var(--controls-height,auto);min-height:0}.top-controls>.card{padding:10px;overflow:auto;min-height:0;height:100%}.top-controls>.card:first-child{display:grid;grid-template-columns:1fr 1.2fr;gap:6px 12px}.control-title{grid-column:1/-1;display:flex;justify-content:space-between;align-items:center;gap:8px}.control-title h2{margin:0;font-size:16px}.top-controls .algorithm-grid{margin:0;gap:7px}.top-controls .endpoint-grid{grid-column:1/-1;grid-template-columns:35px repeat(3,minmax(0,1fr)) 35px repeat(2,minmax(0,1fr));gap:6px}.top-controls .endpoint-grid>span{display:none}.top-controls .endpoint-grid strong{padding-top:14px;font-size:12px}.top-controls select,.top-controls input[type=number]{padding:5px 7px;font-size:13px}.top-controls label{font-size:11px}.top-controls .action-row{margin:0;gap:6px;align-items:center}.top-controls button{font-size:12px;padding:6px 9px}.top-controls #nav-dispatch{font-size:12px;margin:0;align-self:center}.top-controls #navigation-help{grid-column:1/-1;margin:0;padding-top:5px}.process-manager h2{font-size:16px;margin:0 0 7px}.process-manager button{margin:2px;padding:6px 8px}.process-manager .records-links{margin-top:8px;padding-top:7px;gap:7px 13px}.process-manager .records-links a{font-size:12px}.process-manager details{margin-top:7px;padding-top:6px}.views-grid{flex:1;min-height:160px;margin:0;gap:0;grid-template-columns:minmax(0,1fr) 7px minmax(0,1fr) 7px minmax(0,1fr)}.views-grid>section{min-height:0;overflow:hidden;display:flex;flex-direction:column}.route-panel{padding:0}.view-stage{flex:1;min-height:0}.top-controls .scene-row{grid-template-columns:58px 1fr}}
.header-actions{display:flex;gap:6px;align-items:center}.header-actions button{font-size:12px;padding:5px 9px;background:#f7fbf9;color:#245c4b;border-color:#bfd2c8}body:not(.controls-collapsed):not(.view-focus) #quick-cancel{display:none}.control-title{display:flex;justify-content:space-between;align-items:center;gap:8px}.view-stage{position:relative;overflow:hidden;background:#f4f7f5;touch-action:none}.view-stage img{position:absolute;inset:0;width:100%;height:100%;object-fit:contain;transform-origin:center;will-change:transform;user-select:none;-webkit-user-drag:none}.view-stage canvas{position:absolute;inset:0;width:100%;height:100%;border-radius:0;touch-action:none}.view-tools{display:flex;align-items:center;gap:3px;margin-left:auto;white-space:nowrap}.view-tools button{background:#fff;color:#386251;border:1px solid #cfddd4;padding:3px 5px;font-size:11px;border-radius:4px}.view-tools button[aria-pressed=true]{background:#d7eee1}.view-tools span{font-size:10px;color:#7b8e84;min-width:29px;text-align:center}.frame-head,.route-panel .preview-heading{display:flex;align-items:center;gap:7px;flex-wrap:wrap;flex:none;margin:0;padding:6px 8px;min-height:35px;border-bottom:1px solid #e1e9e4}.frame-head strong,.route-panel h3{font-size:13px}.frame-head>span{font-size:10px;white-space:nowrap}.route-panel #tracking-status{flex:none;white-space:nowrap;text-overflow:ellipsis;overflow:hidden;padding:3px 7px;margin:0;font-size:10px}.workspace-splitter{touch-action:none;position:relative;outline-offset:-2px}.workspace-splitter:after{content:'';position:absolute;background:#c5d3cb;border-radius:3px}.vertical{cursor:col-resize}.vertical:after{width:3px;height:32px;left:2px;top:calc(50% - 16px)}.horizontal{height:8px;flex:none;cursor:row-resize}.horizontal:after{height:3px;width:40px;top:2px;left:calc(50% - 20px)}body.controls-collapsed #top-controls,body.controls-collapsed #top-resize{display:none}.views-grid>section.focused{display:flex}body.view-focus #top-controls,body.view-focus #top-resize,body.view-focus .vertical,body.view-focus #views-grid>section:not(.focused){display:none}body.view-focus #views-grid{grid-template-columns:minmax(0,1fr)!important}
@media(max-width:1100px) and (min-width:801px){.top-controls{grid-template-columns:minmax(0,1.6fr) minmax(0,1fr)}.top-controls>.card:first-child{grid-template-columns:1fr}.control-title,.top-controls .endpoint-grid,.top-controls #navigation-help{grid-column:1/-1}.top-controls .endpoint-grid{grid-template-columns:26px repeat(3,minmax(0,1fr))}.top-controls .endpoint-grid>span{display:block}.top-controls #nav-dispatch{grid-column:1/-1}}
@media(max-width:800px){.header-actions{flex-wrap:wrap}.control-title{align-items:flex-start;flex-direction:column}.views-grid{display:grid;grid-template-columns:1fr!important;gap:10px}.view-stage{height:clamp(280px,55vh,500px);touch-action:pan-y}.view-stage canvas{touch-action:pan-y}.workspace-splitter{display:none}.view-tools{flex-wrap:wrap}.top-controls{height:auto!important}.top-controls>.card{height:auto}.frame img{height:100%}body.view-focus{height:100dvh;overflow:hidden;display:flex;flex-direction:column}body.view-focus main{flex:1;min-height:0;display:flex;padding:6px}body.view-focus #views-grid{flex:1;min-height:0;display:flex}body.view-focus section.focused{flex:1;min-height:0;display:flex;flex-direction:column}body.view-focus .view-stage{flex:1;min-height:0;height:auto}}
'''


SCRIPT=r'''
(()=>{
 const keys=['route','rv','gz'],panes={route:$('route-view'),rv:$('rviz-view'),gz:$('gazebo-view')};
 const views=Object.fromEntries(keys.map(key=>[key,{zoom:1,x:0,y:0,fit:null,follow:false,key:null}]));
 let lastRoute=null,lastRoad=true,focused=null,weights=[1,1,1],redrawPending=false;
 window.workspaceViews=views;
 function publish(key){const v=views[key],stage=$(key+'-stage');stage.dataset.zoom=String(v.zoom);stage.dataset.panX=String(v.x);stage.dataset.panY=String(v.y);if(v.fit){stage.dataset.centerX=String(v.fit.cx);stage.dataset.centerY=String(v.fit.cy)}$(key+'-level').textContent=Math.round(v.zoom*100)+'%';if(key==='route')$('route-follow').setAttribute('aria-pressed',String(v.follow));else $(key==='rv'?'rv':'gz').style.transform=`translate(${v.x}px,${v.y}px) scale(${v.zoom})`;}
 function redraw(){if(redrawPending)return;redrawPending=true;requestAnimationFrame(()=>{redrawPending=false;const c=$('nav-map'),stage=$('route-stage'),w=Math.max(1,Math.round(stage.clientWidth)),h=Math.max(1,Math.round(stage.clientHeight));if(c.width!==w)c.width=w;if(c.height!==h)c.height=h;if(lastRoute)navigationTransform=paintTracking(c,lastRoute,lastRoad);keys.forEach(publish)})}
 window.onRoutePaint=(v,road)=>{lastRoute=v;lastRoad=road;};
 window.routeViewportTransform=(canvas,v,b)=>{const camera=views.route,key=(v.plan_id||v.task_id||'empty')+'|'+(v.frame_id||'world')+'|'+lastRoad;
  if(!camera.fit||camera.key!==key){camera.key=key;camera.fit={cx:(b.minx+b.maxx)/2,cy:(b.miny+b.maxy)/2,width:b.maxx-b.minx,height:b.maxy-b.miny};camera.zoom=1;camera.x=camera.y=0;camera.follow=false;}
  if(camera.follow&&v.vehicle_live&&v.vehicle){camera.fit.cx=v.vehicle.x_m;camera.fit.cy=v.vehicle.y_m;}
  const f=camera.fit,scale=Math.min((canvas.width-40)/f.width,(canvas.height-40)/f.height)*camera.zoom;
  publish('route');return {scale,minx:f.cx+(20-canvas.width/2-camera.x)/scale,miny:f.cy+(20-canvas.height/2+camera.y)/scale,
    xy:p=>[canvas.width/2+(p[0]-f.cx)*scale+camera.x,canvas.height/2-(p[1]-f.cy)*scale+camera.y]};
 };
 function zoom(key,factor,clientX,clientY){const v=views[key],box=$(key+'-stage').getBoundingClientRect(),old=v.zoom;v.zoom=Math.min(8,Math.max(1,v.zoom*factor));const ratio=v.zoom/old,px=clientX===undefined?0:clientX-box.left-box.width/2,py=clientY===undefined?0:clientY-box.top-box.height/2;v.x=px-(px-v.x)*ratio;v.y=py-(py-v.y)*ratio;publish(key);redraw();}
 function reset(key){Object.assign(views[key],{zoom:1,x:0,y:0,fit:null,follow:false});publish(key);redraw();}
 function maximize(key){if(focused===key){focused=null;document.body.classList.remove('view-focus');}else{focused=key;document.body.classList.add('view-focus');}keys.forEach(k=>{panes[k].classList.toggle('focused',k===focused);$(k+'-maximize').textContent=k===focused?'还原':'单窗';});redraw();}
 keys.forEach(key=>{const stage=$(key+'-stage');publish(key);$(key+'-zoom-in').onclick=()=>zoom(key,1.25);$(key+'-zoom-out').onclick=()=>zoom(key,1/1.25);$(key+'-reset').onclick=()=>reset(key);$(key+'-maximize').onclick=()=>maximize(key);
  stage.addEventListener('wheel',e=>{e.preventDefault();zoom(key,Math.exp(-Math.max(-100,Math.min(100,e.deltaY))*.004),e.clientX,e.clientY)},{passive:false});
  let drag=null,suppressUntil=0;
  stage.addEventListener('pointerdown',e=>{if(e.button!==0)return;drag={id:e.pointerId,x:e.clientX,y:e.clientY,baseX:views[key].x,baseY:views[key].y,moved:false};});
  window.addEventListener('pointermove',e=>{if(!drag||drag.id!==e.pointerId)return;const dx=e.clientX-drag.x,dy=e.clientY-drag.y;if(!drag.moved&&Math.hypot(dx,dy)<4)return;if(!drag.moved){drag.moved=true;stage.setPointerCapture(e.pointerId);}views[key].x=drag.baseX+dx;views[key].y=drag.baseY+dy;views[key].follow=false;e.preventDefault();publish(key);redraw();});
  function end(e){if(!drag||drag.id!==e.pointerId)return;if(drag.moved){suppressUntil=performance.now()+250;if(stage.hasPointerCapture(e.pointerId))stage.releasePointerCapture(e.pointerId);}drag=null;}
  window.addEventListener('pointerup',end);window.addEventListener('pointercancel',end);stage.addEventListener('click',e=>{if(performance.now()<suppressUntil){e.preventDefault();e.stopImmediatePropagation();}else if(key!=='route')e.preventDefault();},true);
  new ResizeObserver(redraw).observe(stage);
 });
 $('route-follow').onclick=()=>{views.route.follow=!views.route.follow;views.route.x=views.route.y=0;publish('route');redraw();};
 $('toggle-controls').onclick=()=>{document.body.classList.toggle('controls-collapsed');$('toggle-controls').textContent=document.body.classList.contains('controls-collapsed')?'展开设置':'收起设置';redraw();};
 $('quick-cancel').onclick=()=>$('cancel').click();
 function columns(){const [a,b,c]=weights;$('views-grid').style.gridTemplateColumns=`minmax(0,${a}fr) 7px minmax(0,${b}fr) 7px minmax(0,${c}fr)`;redraw();}
 function resetLayout(){weights=[1,1,1];columns();$('top-controls').style.removeProperty('--controls-height');document.body.classList.remove('controls-collapsed');$('toggle-controls').textContent='收起设置';if(focused)maximize(focused);redraw();}
 $('reset-layout').onclick=resetLayout;
 function bindSplitter(element,onMove,onKey){let drag=null;element.addEventListener('pointerdown',e=>{if(e.button!==0)return;e.preventDefault();drag=onMove(e,null,true);element.setPointerCapture(e.pointerId)});element.addEventListener('pointermove',e=>{if(drag)onMove(e,drag,false)});element.addEventListener('pointerup',()=>drag=null);element.addEventListener('pointercancel',()=>drag=null);element.addEventListener('dblclick',resetLayout);element.addEventListener('keydown',e=>{if(['ArrowLeft','ArrowRight','ArrowUp','ArrowDown'].includes(e.key)){e.preventDefault();onKey(e.key)}});}
 [['split-route-rv',0],['split-rv-gz',1]].forEach(([id,index])=>bindSplitter($(id),(e,start,init)=>{if(init)return {x:e.clientX,widths:keys.map(k=>panes[k].getBoundingClientRect().width)};const total=start.widths[index]+start.widths[index+1],left=Math.max(140,Math.min(total-140,start.widths[index]+e.clientX-start.x));weights=[...start.widths];weights[index]=left;weights[index+1]=total-left;columns();},key=>{const widths=keys.map(k=>panes[k].getBoundingClientRect().width),delta=key==='ArrowLeft'?-15:15;if(widths[index]+delta<140||widths[index+1]-delta<140)return;weights=widths;weights[index]+=delta;weights[index+1]-=delta;columns();}));
 bindSplitter($('top-resize'),(e,start,init)=>{if(init)return {y:e.clientY,height:$('top-controls').getBoundingClientRect().height};const height=Math.max(100,Math.min(innerHeight*.6,start.height+e.clientY-start.y));$('top-controls').style.setProperty('--controls-height',height+'px');redraw();},key=>{const height=$('top-controls').getBoundingClientRect().height+(key==='ArrowUp'?-15:15);$('top-controls').style.setProperty('--controls-height',Math.max(100,Math.min(innerHeight*.6,height))+'px');redraw();});
 const oldRender=renderNavigation;renderNavigation=function(s){oldRender(s);$('quick-cancel').disabled=!s.task_running;};
 document.addEventListener('keydown',e=>{if(e.key==='Escape'&&focused)maximize(focused)});
 redraw();
})();
'''
