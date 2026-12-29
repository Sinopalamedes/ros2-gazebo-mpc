"""Local, experiment-only P2 console. Sends a task to the real P2 supervisor."""
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import threading
import time
from uuid import uuid4

from feedback_agent.execution.transport import HttpTransport
from feedback_agent.demo.window_feed import WindowFeed

HTML='''<!doctype html><html lang="zh"><meta charset="utf-8"><title>P2 · Gazebo · RViz 三方同屏联调</title>
<style>*{box-sizing:border-box}body{margin:0;background:#122a23;color:#173e35;font:18px "Microsoft Yahei",sans-serif}header{height:78px;padding:14px 24px;color:white}h1{margin:0;font-size:27px}header small{font-size:16px;color:#bfe2ce}.layout{height:958px;display:grid;grid-template-columns:770px 1fr;gap:12px;padding:0 14px}.layout>*{min-height:0}.console{overflow:hidden;background:#edf3f0;border-radius:12px;padding:18px}h2{font-size:23px;margin:0 0 12px}p{margin:6px 0}button{background:#167b59;color:white;border:0;border-radius:8px;font-size:22px;padding:12px 22px}button:disabled{opacity:.5}#state{font-size:25px;color:#167b59}code{font-size:15px}.box{background:white;padding:12px;border-radius:9px;margin-bottom:10px}canvas{display:block;width:100%;height:205px;background:#f6faf7}li{font-size:16px;margin:4px 0}ul{margin:8px 0;padding-left:23px}.windows{display:grid;grid-template-rows:1fr 1fr;gap:12px}.window{background:#07110e;border-radius:10px;overflow:hidden;color:#d5ecde}.label{height:29px;padding:4px 12px;font-size:17px}.window img{display:block;width:100%;height:438px;object-fit:contain}footer{height:44px;padding:10px 24px;color:#bdd7c9;font-size:16px}</style>
<header><h1>P2 控制台 → P1 执行 → Gazebo / RViz｜同一次任务，三方同屏</h1><small>实际界面连续采集 · 单目标 [8,3] m · 无 RL / LLM · 点击下发后才启动跟踪</small></header>
<div class="layout"><main class="console"><section class="box"><h2>P2 任务与决策控制台</h2><button id="start">下发任务并开始执行</button><p>阶段：<strong id="state">等待连接</strong></p><p id="result"></p><p id="vehicle">等待车辆反馈</p></section>
<section class="box"><p>run：<code id="run"></code></p><p>request：<code id="request">尚未下发</code></p><p>action：<code id="action">尚未受理</code></p></section>
<section class="box"><h2>规划参考与实际反馈轨迹</h2><canvas id="map" width="650" height="250"></canvas><small>灰绿：参考；绿色：反馈。world / 后轴。</small></section>
<section class="box"><h2>下发 → 受理 → 运行 → 到达 / 停稳</h2><ul id="events"></ul></section></main>
<aside class="windows"><section class="window"><div class="label">P1 / Gazebo 实际窗口 · 相机跟随车辆</div><img id="gz" alt="Gazebo实际画面"></section><section class="window"><div class="label">P1 / RViz 实际窗口 · 绿色参考 / 青色实测轨迹</div><img id="rv" alt="RViz实际画面"></section></aside></div>
<footer>取图进程与任务执行隔离｜画面不可用时显示占位提示，反馈过期不显示为当前速度｜有监督 ROS，独立租约尚未接入</footer>
<script>let busy=false;const $=x=>document.getElementById(x);$('start').onclick=async()=>{busy=true;$('start').disabled=true;await fetch('/start',{method:'POST',headers:{'X-Run-Token':'TOKEN'}})};
async function poll(){try{const s=await(await fetch('/state')).json();$('state').textContent=s.phase;$('run').textContent=s.run_id;$('request').textContent=s.request_id||'尚未下发';$('action').textContent=s.action_id||'尚未受理';$('start').disabled=busy||s.started;$('result').textContent=s.result||'';const v=s.observation?.vehicle_state;if(s.observation_stale){$('vehicle').textContent='Observation stale: current position / speed unknown';}else if(v)$('vehicle').textContent=`位置 (${v.x_m.toFixed(2)}, ${v.y_m.toFixed(2)}) m　速度 ${v.speed_mps.toFixed(3)} m/s`;$('events').replaceChildren(...s.events.slice(-7).map(x=>{const li=document.createElement('li');li.textContent=x;return li}));let c=$('map').getContext('2d');c.clearRect(0,0,650,250);const X=x=>35+x*66,Y=y=>210-y*48;c.strokeStyle='#d9e4db';for(let i=0;i<10;i++){c.beginPath();c.moveTo(X(i),10);c.lineTo(X(i),230);c.stroke()}for(const [p,col] of [[s.reference,'#9eaf9a'],[s.trajectory,'#1a9a70']]){if(!p?.length)continue;c.strokeStyle=col;c.lineWidth=3;c.beginPath();p.forEach((r,i)=>i?c.lineTo(X(r[0]),Y(r[1])):c.moveTo(X(r[0]),Y(r[1])));c.stroke()}if(v){c.fillStyle='#174e3b';c.fillRect(X(v.x_m)-8,Y(v.y_m)-5,16,10)}c.fillStyle='#dd8d37';c.beginPath();c.arc(X(8),Y(3),6,0,7);c.fill()}catch(e){}setTimeout(poll,200)}poll();function refresh(id,url){const im=$(id);im.onload=()=>setTimeout(()=>im.src=url+'?t='+Date.now(),120);im.onerror=()=>setTimeout(()=>im.src=url+'?t='+Date.now(),500);im.src=url}refresh('gz','/gazebo.jpg');refresh('rv','/rviz.jpg');</script></html>'''


class Console:
    def __init__(self,output,identity,url,launch_id):
        self.output=Path(output);self.identity=identity;self.url=url
        self.feed=WindowFeed(output,launch_id)
        self.go=threading.Event();self.stop=threading.Event();self.lock=threading.RLock()
        self.state=dict(run_id=identity['run_id'],phase='待命：尚未下发任务',started=False,
                        events=['P1 服务就绪；尚未提交路径'],reference=[],trajectory=[])
        token=uuid4().hex;owner=self
        class Handler(BaseHTTPRequestHandler):
            def log_message(self,*args):pass
            def do_GET(self):
                if self.path.split('?')[0] in ('/gazebo.jpg','/rviz.jpg'):
                    body=owner.window_image('gazebo' if self.path.startswith('/gazebo') else 'rviz');kind='image/jpeg'
                elif self.path=='/':body=HTML.replace('TOKEN',token).encode();kind='text/html; charset=utf-8'
                elif self.path=='/state':
                    with owner.lock:
                        snapshot=dict(owner.state)
                        snapshot['observation_stale']=time.monotonic()-owner.state.get('observed_wall',0)>2
                        body=json.dumps(snapshot,ensure_ascii=False).encode()
                    kind='application/json'
                else:self.send_error(404);return
                self.send_response(200);self.send_header('Content-Type',kind);self.send_header('Content-Length',str(len(body)));self.end_headers();self.wfile.write(body)
            def do_POST(self):
                if self.path!='/start' or self.headers.get('X-Run-Token')!=token:self.send_error(403);return
                with owner.lock:
                    if owner.state['started']:self.send_error(409);return
                    owner.state.update(started=True,phase='执行：提交已校验路径')
                    owner.state['events'].append('用户确认执行 → 复核起点并下发已校验路径')
                owner.go.set();self.send_response(202);self.end_headers()
        self.server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
        self.server.daemon_threads=True
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
        self.reader=threading.Thread(target=self.read,daemon=True);self.reader.start()
        (self.output/'console-ready.json').write_text(json.dumps(dict(url=f'http://127.0.0.1:{self.server.server_port}',**identity)),encoding='utf-8')
    def window_image(self,key):
        # No X11 work or state lock on HTTP request/Journal threads.
        return self.feed.image(key)

    def read(self):
        client=HttpTransport(self.url,timeout_s=1)
        while not self.stop.wait(.1):
            try:
                o=client('observe',dict(episode_id=self.identity['episode_id']))
                if (o['run_id'],o['episode_id'])!=(self.identity['run_id'],self.identity['episode_id']):continue
                with self.lock:
                    self.state['observation']=o
                    self.state['observed_wall']=time.monotonic()
                    self.state['trajectory'].append([o['vehicle_state']['x_m'],o['vehicle_state']['y_m']])
                    self.state['trajectory']=self.state['trajectory'][-1500:]
            except Exception:pass
    def publish(self,event):
        with self.lock:
            kind=event['event'];message=None
            if kind=='phase':self.state['phase']=event['phase']
            if kind=='intent' and event['tool']=='navigate_to':
                self.state['request_id']=event['request_id'];message='P2 发送路径请求：'+event['request_id'][:12]
            if kind=='action_bound':self.state['action_id']=event['action_id'];message='P1 受理动作：'+event['action_id'][:12]
            if kind=='result':
                r=event['result']
                if r.get('state')=='running' and self.state.get('running')!=r.get('action_id'):
                    self.state['running']=r['action_id'];message='P1 动作已进入 running，开始跟踪'
            if kind=='passive_decision':message='P2 被动事件：'+event['trigger']+' → '+event['decision']
            if kind=='step_verified':message='P2 到达核验通过：'+event['point_id']
            if kind=='cleanup':message='P2 停稳核验：'+str(event['stop_verified'])
            if message:self.state['events'].append(message)
    def finish(self,result):
        with self.lock:self.state.update(phase='任务结束',result=result['state']+' / '+result['reason']+' | primary: '+result.get('primary_reason',result['reason']),stop_verified=result.get('stop_verified'))
        (self.output/'console-final.json').write_text(json.dumps(self.state,ensure_ascii=False,indent=2),encoding='utf-8')
    def close(self):
        self.stop.set();self.reader.join(2);self.server.shutdown();self.server.server_close();self.thread.join(2);self.feed.close()


class Journal:
    def __init__(self,stream,console):self.stream=stream;self.console=console
    def write(self,text):self.stream.write(text);self.stream.flush();self.console.publish(json.loads(text))
    def flush(self):self.stream.flush()
