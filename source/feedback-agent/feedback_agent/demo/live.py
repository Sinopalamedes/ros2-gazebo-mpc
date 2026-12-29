"""Persistent P2 console; explicit provider and task lifecycle operations."""
import argparse
import json
import os
from pathlib import Path
import signal
import threading
from .runtime import Runtime
from .workspace_console import Console

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--port',type=int)
    parser.add_argument('--rviz-config',type=Path)
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--domain',type=int,default=146)
    parser.add_argument('--start-p1',action='store_true')
    args=parser.parse_args()
    if os.name!='posix':parser.error('LINUX_WSL_REQUIRED')
    if args.port is not None and not 0<=args.port<=65535:parser.error('INVALID_PORT')
    if not 0<=args.domain<=232:parser.error('INVALID_ROS_DOMAIN')
    if args.rviz_config and (args.headless or not args.rviz_config.is_file()):parser.error('INVALID_RVIZ_CONFIG')
    args.output=args.output.resolve()
    previous=args.output/'console-ready.json'
    port=args.port if args.port is not None else (json.loads(previous.read_text())['port'] if previous.exists() else 0)
    display=args.rviz_config or (None if args.headless else Path(__file__).resolve().parents[2]/'examples/gazebo/overview.rviz')
    runtime=Runtime(args.output,rviz_config=display,headless=args.headless,ros_domain=args.domain)
    console=Console(runtime,port)
    previous.write_text(json.dumps(dict(url=console.url,port=console.server.server_port,pid=os.getpid())))
    print(console.url,flush=True)
    requested=threading.Event()
    signal.signal(signal.SIGINT,lambda *_:(runtime.cancelled.set(),requested.set()))
    signal.signal(signal.SIGTERM,lambda *_:(runtime.cancelled.set(),requested.set()))
    if args.start_p1:runtime.command('launch')
    try:
        while not runtime.closed.wait(.2):
            if requested.is_set() and not runtime.busy:
                requested.clear()
                if runtime.safe:runtime.command('exit')
                else:runtime.error='Stop unverified; stop P1 explicitly before exiting P2'
    finally:console.close()

if __name__=='__main__':main()
