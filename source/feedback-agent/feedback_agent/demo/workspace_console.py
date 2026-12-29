"""Persistent loopback console. Closing a task/provider does not close this server."""
import base64
import html
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
from uuid import uuid4
from .navigation_console import PANEL as NAVIGATION_PANEL, SCRIPT as NAVIGATION_SCRIPT


HTML = r'''<!doctype html><html lang="zh"><meta charset="utf-8"><title>P2 常驻任务控制台</title>
<style>*{box-sizing:border-box}body{margin:0;background:#102c25;color:#153d34;font:17px sans-serif}header{padding:18px;color:white}h1{font-size:26px;margin:0}main{display:grid;grid-template-columns:minmax(480px,43%) 1fr;gap:14px;padding:0 16px 20px}.card{background:#edf5f0;border-radius:12px;padding:16px;margin-bottom:12px}button,select{font:inherit;padding:9px;margin:4px;border-radius:6px;border:1px solid #809b8d}button{background:#167b59;color:white;cursor:pointer}button:disabled{opacity:.4;cursor:default}h2{font-size:21px;margin:4px 0 12px}.frame{background:#081912;color:white;border-radius:12px;padding:10px;margin-bottom:12px}.frame img{width:100%;height:360px;object-fit:contain}.frame span{display:block;font-size:15px;color:#bddbc9}canvas{width:100%;height:210px;background:#f7faf8}pre{white-space:pre-wrap;word-break:break-all;font-size:14px}.error{color:#ab3823}small{color:#496a5e}@media(max-width:900px){main{display:block}}</style>
<header><h1>P2 常驻任务控制台 → P1 执行 → Gazebo / RViz</h1><div id="phase">连接P2中</div></header>
<main><section><div class="card"><h2>运行管理</h2><button id="connect">连接当前 P1</button><button id="launch">启动新的 P1 仿真</button><button id="stop_p1">停止车辆 · 保留 P1</button><button id="resume">从当前位置继续任务</button><button id="close_p1">关闭仿真／P1</button><select id="world"><option value="empty">空旷场景</option><option value="route-obstacle">已知静态障碍</option></select><button id="reset">显式重置仿真场景</button><button id="exit">保存结果并退出 P2</button><p id="connection"></p><small>停止车辆不销毁实例。只有关闭仿真或显式重置才结束场景；连接不会创建新场景。</small><p id="error" class="error"></p></div>
<div class="card"><h2>多点任务与方案选择</h2><select id="target" multiple size="3"><option value="C">C · (4,0)</option><option value="A" selected>A · (8,3)</option><option value="B">B · (10,5)</option></select><small>按住Ctrl选择多个点；固定顺序为列表顺序C→A→B。</small><br><label><input type="checkbox" id="optimize">允许比较访问顺序</label><label><input type="checkbox" id="relay">允许中继点C</label><button id="plan">生成候选方案</button><select id="candidate"><option value="">直接执行所选顺序</option></select><pre id="alternatives"></pre><button id="start">下发任务并开始执行</button><button id="cancel">取消任务</button><button id="verify">重新核验停稳</button><button id="new">新建任务</button><button id="provider_event">测试：P1提前终止当前动作</button><p id="vehicle"></p><strong id="result">暂无任务</strong><pre id="identity"></pre></div>
<div class="card"><h2>事件、证据与决策</h2><pre id="decisions" style="max-height:190px;overflow:auto">暂无事件</pre><small>障碍信息来自已知静态场景；零速不等于障碍。测试事件会单独记录来源。</small></div>
<div class="card"><h2>参考与实际反馈轨迹</h2><canvas id="map" width="700" height="250"></canvas><small>结果会保存；历史轨迹不是车辆当前状态。</small></div>
<div class="card"><h2>任务历史</h2><select id="history"><option value="">选择已保存任务</option></select><button id="view">查看历史</button><a id="export" target="_blank">打开离线报告</a><pre id="events"></pre></div></section>
<aside><div class="frame">Gazebo<span id="gz-label">暂无画面</span><img id="gz" alt="暂无已保存的Gazebo画面"></div><div class="frame">RViz<span id="rv-label">暂无画面</span><img id="rv" alt="暂无已保存的RViz画面"></div></aside></main>
<script>const $=id=>document.getElementById(id);let state={},alive=true,operationError='';const token='TOKEN';
async function command(action,args={}){try{let report;if(action==='exit')report=await(await fetch('/report')).text();const response=await fetch('/'+action,{method:'POST',headers:{'Content-Type':'application/json','X-Run-Token':token},body:JSON.stringify(args)});const value=await response.json();if(!response.ok)throw Error(value.error);operationError='';$('error').textContent='';if(action==='exit'){alive=false;document.open();document.write(report);document.close();}}catch(e){operationError=e.message;$('error').textContent=operationError}}
for(const action of ['connect','launch','stop_p1','resume','close_p1','reset','exit','new','verify'])$(action).onclick=()=>command(action,{world:$('world').value,task_id:state.current_task_id});
const points=()=>Array.from($('target').selectedOptions).map(o=>o.value);$('start').onclick=()=>command('start',{targets:points(),candidate_id:$('candidate').value});$('plan').onclick=()=>command('plan',{targets:points(),optimize:$('optimize').checked,relay:$('relay').checked});$('provider_event').onclick=()=>command('provider_event',{task_id:state.current_task_id});$('cancel').onclick=()=>command('cancel',{task_id:state.current_task_id});$('view').onclick=()=>command('history',{task_id:$('history').value});
function describe(d){const n={VERIFY_CHECKPOINT:'\u6838\u9a8c\u5230\u8fbe\uff0c\u63a8\u8fdb\u4e0b\u4e00\u70b9',STOP_TASK:'\u7ec8\u6b62\u5f53\u524d\u4efb\u52a1\u5e76\u6838\u9a8c\u505c\u8f66',STOP_AND_VERIFY:'\u505c\u6b62\u5e76\u6838\u9a8c',found:'\u8def\u7ebf\u901a\u8fc7\u51e0\u4f55\u68c0\u67e5',REJECT:'\u62d2\u7edd\u6b64\u5019\u9009',RECOMMEND:'\u5f53\u524d\u53ef\u884c\u5019\u9009\u4e2d\u8ddd\u79bb\u6700\u77ed'};return ['\u4e8b\u4ef6: '+d.trigger,'\u6765\u6e90: '+d.source,'\u8bc1\u636e: '+JSON.stringify(d.evidence||d.order||d.point||''),'\u51b3\u7b56: '+(n[d.selected]||d.selected),'\u539f\u56e0: '+(d.reason||'')].join('\n')}function draw(task){if(state.plans&&state.phase.includes('CANDIDATE')){const chosen=state.plans.candidates.find(c=>c.id===$('candidate').value);task={reference:chosen?.poses||[],trajectory:[],known_obstacles:state.known_obstacles}}const c=$('map').getContext('2d');c.clearRect(0,0,700,250);for(const o of task?.known_obstacles||[]){const [x,y]=o.center_xy_m,[w,h]=o.size_xyz_m;c.fillStyle='#dd8b55';c.fillRect(25+(x-w/2)*55,225-(y+h/2)*35,w*55,h*35)}for(const [rows,color] of [[task?.reference,'#a5b3a4'],[task?.trajectory,'#159c73']]){if(!rows?.length)continue;c.beginPath();c.lineWidth=3;c.strokeStyle=color;rows.forEach((p,i)=>i?c.lineTo(25+p[0]*55,225-p[1]*35):c.moveTo(25+p[0]*55,225-p[1]*35));c.stroke()}}
async function poll(){if(!alive)return;try{state=await(await fetch('/state')).json();$('phase').textContent=state.phase;$('connection').textContent=state.connected?'P1已连接':'P1离线／未连接，P2仍在运行';$('error').textContent=state.error||operationError;const t=state.task;$('result').textContent=t?`${t.state} / ${t.reason||'执行中'} · 停稳核验：${t.stop_verified??'尚未结束'}`:'暂无任务';$('identity').textContent=t?JSON.stringify({task_id:t.task_id,target:t.target,run:t.identity?.run_id,action:t.action_id},null,2):'';const v=state.observation?.vehicle_state;$('vehicle').textContent=state.observation_fresh&&v?`当前位置 (${v.x_m.toFixed(2)}, ${v.y_m.toFixed(2)}) m，速度 ${v.speed_mps.toFixed(3)} m/s`:'当前车辆状态未知；下方结果是已保存记录';$('events').textContent=JSON.stringify(t?.events?.slice(-6)||[],null,2);draw(t);
$('start').disabled=state.busy||!state.connected||!state.observation_fresh||!state.safe||(state.plans&&!state.plans.recommended);$('cancel').disabled=!state.task_running;for(const id of ['connect','launch','stop_p1','resume','close_p1','reset','exit','new','verify'])$(id).disabled=state.busy||(id==='exit'&&!state.safe);$('connect').disabled=state.busy||state.connected;$('verify').disabled=state.busy||state.safe||!state.connected;$('stop_p1').disabled=!state.connected||(state.busy&&!state.task_running);$('launch').disabled=state.busy||state.connected;$('connect').disabled=state.busy||(state.connected&&state.observation_fresh);$('resume').disabled=state.busy||!state.connected||!state.safe||!state.paused;$('plan').disabled=state.busy||!state.connected||!state.observation_fresh||!state.safe;$('provider_event').disabled=!state.task_running||!t?.action_id;const plan=state.plans;if(plan){if($('candidate').dataset.plan!==plan.plan_id){$('candidate').replaceChildren(...plan.candidates.map(c=>{const o=new Option(c.order.join(' -> ')+(c.feasible?' | '+c.length_m.toFixed(2)+' m':' | rejected: '+c.reason),c.id);o.disabled=!c.feasible;return o}));$('candidate').value=plan.recommended||'';$('candidate').dataset.plan=plan.plan_id}$('alternatives').textContent=plan.candidates.map(c=>c.order.join(' -> ')+': '+(c.feasible?c.length_m.toFixed(2)+' m':c.reason)).join('\n')}else{$('candidate').replaceChildren(new Option('Direct selected order',''));$('candidate').dataset.plan='';$('alternatives').textContent=''}const decisions=state.phase.includes('CANDIDATE')?(state.plans?.decisions||[]):(t?.decisions||[]);$('decisions').textContent=decisions.slice(-5).map(d=>describe(d)).join('\n');const choice=$('history').value;const options=state.history.map(h=>new Option(`${h.target} · ${h.state} · ${h.saved_at}`,h.task_id));$('history').replaceChildren(new Option('选择已保存任务',''),...options);$('history').value=choice;$('export').href=t?'/report/'+t.task_id:'/report';for(const [key,id] of [['gazebo','gz'],['rviz','rv']]){const f=state.frames[key];$(id+'-label').textContent=f.mode+(f.captured_at?' · '+new Date(f.captured_at*1000).toLocaleTimeString():'')}}catch(e){$('connection').textContent='P2连接已断开，保留最后显示结果';$('vehicle').textContent='当前车辆状态未知';for(const id of ['gz','rv'])$(id+'-label').textContent='离线 · 最后显示画面'}setTimeout(poll,400)}
FRAME_REFRESH_SCRIPTpoll();frames();</script></html>'''


from .frame_refresh import SCRIPT as FRAME_REFRESH_SCRIPT
HTML=HTML.replace('FRAME_REFRESH_SCRIPT',FRAME_REFRESH_SCRIPT)

HTML = HTML.replace('<div class="card"><h2>多点任务与方案选择</h2>', NAVIGATION_PANEL+'<div class="card"><h2>多点任务与方案选择</h2>')
HTML = HTML.replace('<option value="route-obstacle">已知静态障碍</option>', '<option value="route-obstacle">已知静态障碍</option><option value="karlsruhe-road">Karlsruhe 同源道路</option>')
HTML = HTML.replace('<option value="karlsruhe-road">Karlsruhe 同源道路</option>', '<option value="karlsruhe-road">Karlsruhe 同源道路</option><option value="karlsruhe-road-obstacle">二维静态障碍 · 可绕行</option><option value="karlsruhe-road-blocked">二维静态障碍 · 道路阻塞</option>')
HTML = HTML.replace('<button id="launch">', '<button id="show_viewers">恢复 / 显示 Gazebo 与 RViz</button><button id="launch">')
HTML = HTML.replace("['connect','launch','stop_p1'", "['connect','launch','show_viewers','stop_p1'")
HTML = HTML.replace('</style>', 'aside{position:sticky;top:12px;align-self:start}.card pre{max-height:300px;overflow:auto}@media(max-width:900px){aside{position:static}}</style>')
HTML = HTML.replace('const t=state.task;', 'renderNavigation(state);renderTaskBinding(state);const t=state.task;')
HTML = HTML.replace("const plan=state.plans;", "if(state.world?.startsWith('karlsruhe-road')){for(const id of ['plan','start','target','candidate'])$(id).disabled=true;}const plan=state.plans;")
HTML = HTML.replace('poll();frames();</script>', NAVIGATION_SCRIPT + 'poll();frames();</script>')
# Navigation callers need to distinguish a rejected command from async acceptance.
HTML=HTML.replace("document.close();}}catch(e)","document.close();}return true;}catch(e)")
HTML=HTML.replace("$('error').textContent=operationError}}", "$('error').textContent=operationError;return false}}")
# Normal navigation owns scene selection; legacy maintenance remains advanced.
import re
_world=re.search(r'<select id="world">.*?</select>',HTML).group()
HTML=HTML.replace(_world,'',1).replace('<h2>导航配置与预览</h2>','<h2>导航配置与预览</h2><p>仿真场景 '+_world+'</p>',1)
_management_start=HTML.index('<div class="card"><h2>运行管理</h2>')
_management_end=HTML.index('<div class="card"><h2>导航配置与预览</h2>')
_management=HTML[_management_start:_management_end]
HTML=HTML[:_management_start]+HTML[_management_end:]
_navigation_end=HTML.index('<div class="card"><h2>多点任务与方案选择</h2>')
HTML=HTML[:_navigation_end]+'<details><summary>高级运行管理</summary>'+_management+'</details>'+HTML[_navigation_end:]
HTML=HTML.replace('<div class="card"><h2>多点任务与方案选择</h2>','<details><summary>高级多点任务与方案选择</summary><div class="card"><h2>多点任务与方案选择</h2>')
HTML=HTML.replace('<div class="card"><h2>事件、证据与决策</h2>','</details><div class="card"><h2>事件、证据与决策</h2>')
HTML=HTML.replace('<button id="cancel">取消任务</button>','')
HTML=HTML.replace('<button id="nav-start" disabled>下发并执行</button>','<button id="nav-start" disabled>下发并执行</button><button id="cancel">取消当前任务并核验停稳</button>')
_draw_start=HTML.index('function draw(task){')
_draw_end=HTML.index('\nasync function poll()',_draw_start)
HTML=HTML[:_draw_start]+'function draw(task){drawTaskOverview(task,state)}'+HTML[_draw_end:]
from .console_layout import compact_layout
HTML=compact_layout(HTML,NAVIGATION_PANEL)


class Console:
    def __init__(self, runtime, port=0):
        self.runtime = runtime; token = uuid4().hex; owner = self
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args): pass
            def send(self, code, body, kind='application/json; charset=utf-8'):
                self.send_response(code); self.send_header('Content-Type', kind)
                self.send_header('Cache-Control', 'no-store'); self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                try: self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError): pass
            def do_GET(self):
                try:
                    path = self.path.split('?')[0]
                    if path == '/': self.send(200, HTML.replace('TOKEN', token).encode(), 'text/html; charset=utf-8')
                    elif path == '/state':
                        value = runtime.snapshot(); value['frames'] = runtime.frame_status()
                        self.send(200, json.dumps(value, ensure_ascii=False).encode())
                    elif path.startswith('/frame/'):
                        body = runtime.image(path.rsplit('/', 1)[1])
                        self.send(200 if body else 404, body or b'', 'image/jpeg')
                    elif path == '/report': self.send(200, owner.report().encode(), 'text/html; charset=utf-8')
                    elif path == '/records':self.send(200,owner.records_page().encode(),'text/html; charset=utf-8')
                    elif path.startswith('/details/'):
                        self.send(200,owner.details_page(path.rsplit('/',1)[1]).encode(),'text/html; charset=utf-8')
                    elif path.startswith('/report/'):
                        self.send(200, runtime.store.report(path.rsplit('/', 1)[1]).encode(), 'text/html; charset=utf-8')
                    else: self.send(404, b'{}')
                except (ValueError, OSError): self.send(404, b'{}')
            def do_POST(self):
                if self.headers.get('X-Run-Token') != token: self.send(403, b'{}'); return
                try:
                    size = int(self.headers.get('Content-Length', '0'))
                    if not 0 <= size <= 4096: raise ValueError('请求过大')
                    arguments = json.loads(self.rfile.read(size) or b'{}')
                    if not isinstance(arguments, dict): raise ValueError('请求格式错误')
                    runtime.command(self.path.lstrip('/'), arguments)
                    self.send(202, b'{"accepted":true}')
                except (ValueError, OSError, KeyError) as error:
                    self.send(409, json.dumps(dict(error=str(error)), ensure_ascii=False).encode())
        self.server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
        self.server.daemon_threads = True
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True); self.thread.start()
        self.url = f'http://127.0.0.1:{self.server.server_port}'

    def report(self):
        state = self.runtime.snapshot()
        if state['task'] and state['task'].get('state') != 'running':
            return self.runtime.store.report(state['task']['task_id'])
        return ('<!doctype html><meta charset="utf-8"><h1>P2离线快照</h1><p>当前车辆状态未知，以下为保存时记录。</p><pre>'
                + html.escape(json.dumps(state, ensure_ascii=False, indent=2)) + '</pre>')

    def records_page(self):
        state=self.runtime.snapshot()
        def location(path):
            value=str(path)
            return 'D:/'+value[7:] if value.startswith('/mnt/d/') else value
        folders=''.join('<li>'+html.escape(name)+'：<code>'+html.escape(location(self.runtime.root/name))+'</code></li>'
                        for name in ('navigation','configurations','tasks'))
        history=''.join('<li><a href="/report/'+html.escape(row['task_id'],quote=True)+'">'
                        +html.escape(str(row.get('target','任务'))+' · '+str(row.get('state',''))+' · '+row['task_id'])+'</a></li>'
                        for row in state['history'][:30])
        return ('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">'
                '<title>记录与保存位置</title><style>body{font:16px/1.7 sans-serif;max-width:1000px;margin:30px auto;padding:0 18px;color:#23483b}code{overflow-wrap:anywhere}a{color:#17654f}li{margin:8px 0}</style>'
                '<h1>记录与保存位置</h1><p>以下为本控制台的本地保存目录，可复制路径到电脑查看。此页面只读，不触发车辆动作。</p><ul>'+folders+'</ul>'
                '<p><a href="/details/navigation">查看当前规划详情</a> · <a href="/details/task">查看当前任务与事件详情</a> · <a href="/report">打开离线报告</a></p>'
                '<h2>最近任务报告</h2><ul>'+(history or '<li>尚无已保存任务。</li>')+'</ul></html>')

    def details_page(self,kind):
        if kind not in ('navigation','task'):raise ValueError('INVALID_DETAILS_KIND')
        value=self.runtime.snapshot()[kind]
        body=json.dumps(value,ensure_ascii=False,indent=2) if value else '尚无对应记录。'
        return ('<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">'
                '<title>详细记录</title><style>body{font:15px/1.6 sans-serif;margin:24px;color:#23483b}pre{white-space:pre-wrap;overflow-wrap:anywhere}</style>'
                '<p><a href="/records">记录与保存位置</a></p><h1>'+('规划详情' if kind=='navigation' else '任务与事件详情')+'</h1><pre>'+html.escape(body)+'</pre>')

    def close(self):
        self.server.shutdown(); self.server.server_close(); self.thread.join(2)
