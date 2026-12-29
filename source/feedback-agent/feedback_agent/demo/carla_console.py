"""Explicit CARLA/P1 console. Does not launch the legacy Gazebo provider."""
import argparse
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import json
from pathlib import Path
import signal
import threading
from uuid import uuid4
from .carla_runtime import CarlaRuntime


def make_server(runtime,port=0):
    token=uuid4().hex
    page=Path(__file__).with_name('carla_console.html').read_text(encoding='utf-8').replace('RUN_TOKEN',token)
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def send(self,status,body,kind='application/json'):
            self.send_response(status);self.send_header('Content-Type',kind)
            self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(body)))
            self.end_headers()
            try:self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError):pass
        def video(self,head=False):
            path=runtime.root.parent/'demo.mp4'
            if not path.is_file():return self.send(404,b'{}')
            size=path.stat().st_size;start=0;end=size-1;status=200
            raw=self.headers.get('Range')
            if raw:
                import re
                match=re.fullmatch(r'bytes=(\d*)-(\d*)',raw)
                if not match or not any(match.groups()):return self.send(416,b'{}')
                left,right=match.groups()
                if left:start=int(left);end=min(size-1,int(right)) if right else size-1
                else:start=max(0,size-int(right))
                if not 0<=start<=end<size:return self.send(416,b'{}')
                status=206
            self.send_response(status);self.send_header('Content-Type','video/mp4')
            self.send_header('Accept-Ranges','bytes');self.send_header('Content-Length',str(end-start+1))
            if status==206:self.send_header('Content-Range',f'bytes {start}-{end}/{size}')
            self.end_headers()
            if not head:
                try:
                    with path.open('rb') as handle:
                        handle.seek(start);remaining=end-start+1
                        while remaining:
                            block=handle.read(min(65536,remaining))
                            if not block:break
                            self.wfile.write(block);remaining-=len(block)
                except (BrokenPipeError,ConnectionResetError):pass
        def do_HEAD(self):
            if self.path.split('?')[0]=='/demo.mp4':return self.video(head=True)
            self.send(404,b'{}')
        def do_GET(self):
            path=self.path.split('?')[0]
            if path=='/demo.mp4':return self.video()
            if path=='/':return self.send(200,page.encode(),'text/html; charset=utf-8')
            if path=='/state':return self.send(200,json.dumps(runtime.snapshot(),allow_nan=False).encode())
            if path=='/camera.jpg':
                with runtime.lock:directory=runtime.directory
                if directory is not None:
                    try:return self.send(200,(directory/'camera.jpg').read_bytes(),'image/jpeg')
                    except OSError:pass
                return self.send(404,b'{}')
            if path=='/result':
                return self.send(200,json.dumps(runtime.snapshot()['result'],indent=2).encode())
            self.send(404,b'{}')
        def do_POST(self):
            if self.headers.get('X-Run-Token')!=token:return self.send(403,b'{}')
            try:
                size=int(self.headers.get('Content-Length','0'))
                if not 0<=size<=1024:raise ValueError('REQUEST_TOO_LARGE')
                data=json.loads(self.rfile.read(size) or b'{}')
                if self.path=='/start':value={'task_id':runtime.start(data.get('profile'),data.get('controller','baseline'),data.get('global_planner','astar'),data.get('policy','detour'))}
                elif self.path=='/cancel':runtime.cancel();value={'cancel_requested':True}
                else:return self.send(404,b'{}')
                self.send(202,json.dumps(value).encode())
            except (ValueError,TypeError,AttributeError) as exc:self.send(409,json.dumps({'error':str(exc)}).encode())
    server=ThreadingHTTPServer(('127.0.0.1',port),Handler);server.daemon_threads=True
    return server


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,default=33154)
    parser.add_argument('--output',type=Path,default=Path('runs/carla-console'))
    parser.add_argument('--open',action='store_true')
    args=parser.parse_args()
    p1=Path(__file__).resolve().parents[3]/'vehicle-execution'
    runtime=CarlaRuntime(args.output.resolve(),p1,p1/'.runtime/carla-m0-py39/Scripts/python.exe')
    server=make_server(runtime,args.port)
    worker=threading.Thread(target=server.serve_forever,daemon=True);worker.start()
    url='http://127.0.0.1:'+str(server.server_port)+'/'
    (runtime.root/'console-ready.json').write_text(json.dumps(dict(url=url,backend='carla')))
    print(url,flush=True)
    if args.open:
        import webbrowser
        webbrowser.open(url)
    stop=threading.Event()
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:stop.set())
    try:stop.wait()
    finally:
        # Never force-kill a controlling child. Keep supervision alive until cancellation settles.
        while not runtime.close():stop.wait(1.)
        server.shutdown();server.server_close();worker.join(2.)


if __name__=='__main__':main()
