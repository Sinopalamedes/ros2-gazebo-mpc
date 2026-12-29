"""python -m feedback_agent.demo --open"""
import argparse
import json
from pathlib import Path
import threading
import webbrowser

from .controller import DemoController
from .server import create_server


def main():
    parser = argparse.ArgumentParser(description="P2本地可视化MVP，无ROS/外部模型")
    parser.add_argument("--port", type=int, default=0, help="0自动选择空闲端口并打印地址")
    parser.add_argument("--backend", choices=("p1", "script"), default="p1")
    parser.add_argument("--speedup", type=float, default=2.0, help="自有P1数学仿真倍率0.5..10")
    parser.add_argument("--run-dir", type=Path, default=Path("runs/demo"))
    parser.add_argument("--max-seconds", type=int, default=18000, help="服务自动退出上限，1..18000秒")
    parser.add_argument("--open", action="store_true", help="启动后打开本地浏览器")
    args = parser.parse_args()
    if not 0 <= args.port <= 65535 or not 1 <= args.max_seconds <= 18000 or not .5 <= args.speedup <= 10:
        parser.error("端口、服务时限或仿真倍率无效")
    controller = DemoController(args.run_dir, backend=args.backend, speedup=args.speedup)
    try:
        server = create_server(controller, args.port)
    except OSError:
        parser.error("本地端口不可用，请用--port 0自动选择")
    url = f"http://127.0.0.1:{server.server_port}"
    print(json.dumps({"url": url, "backend": args.backend, "max_seconds": args.max_seconds}, ensure_ascii=False), flush=True)
    timer = threading.Timer(args.max_seconds, server.shutdown)
    timer.daemon = True
    timer.start()
    if args.open:
        webbrowser.open(url)
    try:
        server.serve_forever(poll_interval=.1)
    except KeyboardInterrupt:
        pass
    finally:
        timer.cancel()
        controller.close()
        server.server_close()


if __name__ == "__main__":
    main()
