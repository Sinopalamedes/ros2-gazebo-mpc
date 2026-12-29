"""Loopback JSON transport over the shared semantic contract (no shell tool)."""
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


class Facade:
    METHODS = {"observe", "navigate_to", "follow_path", "inspect_checkpoint", "get_action", "cancel_action",
               "request_replan", "stop_vehicle", "finish_task"}

    def __init__(self, engine):
        self.engine = engine
        self.condition = threading.Condition(threading.RLock())
        self.inflight = {}
        self.closing = False

    def close(self):
        with self.condition:
            self.closing = True
            self.condition.notify_all()

    def wait_for_observation(self):
        if self.closing:
            raise ValueError('INTERRUPTED: shutting down')
        self.condition.wait(timeout=0.2)
        if self.closing:
            raise ValueError('INTERRUPTED: shutting down')

    def call(self, method, arguments):
        if method not in self.METHODS or not isinstance(arguments, dict):
            raise ValueError("INVALID_ARGUMENT: method or arguments")
        with self.condition:
            if self.closing:
                raise ValueError('INTERRUPTED: shutting down')
            request_id = arguments.get("request_id")
            signature = json.dumps([method, arguments], sort_keys=True, allow_nan=False)
            while request_id and request_id in self.inflight:
                if self.inflight[request_id] != signature:
                    raise ValueError("REQUEST_CONFLICT")
                self.condition.wait(timeout=0.2)
                if self.closing:
                    raise ValueError('INTERRUPTED: shutting down')
            function = getattr(self.engine, method)
            if method == "request_replan":
                # Condition.wait releases the lock while the real backend advances.
                self.inflight[request_id] = signature
                try:
                    return function(**arguments, pump=self.wait_for_observation)
                finally:
                    self.inflight.pop(request_id, None)
                    self.condition.notify_all()
            return function(**arguments)

    def tick(self, *args):
        with self.condition:
            row = self.engine.step(*args)
            self.condition.notify_all()
            return row


def start_server(facade, port):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_POST(self):
            try:
                size = int(self.headers.get("Content-Length", "0"))
                # 允许最多 2048 个参考点的 JSON；仍限制请求体大小。
                if self.path != "/tool" or not 0 < size <= 262144:
                    raise ValueError("INVALID_ARGUMENT")
                payload = json.loads(self.rfile.read(size))
                result = facade.call(payload["method"], payload["arguments"])
                body = {"result": result}
                code = 200
            except (ValueError, KeyError, TypeError) as error:
                body = {"error": str(error)}
                code = 400
            encoded = json.dumps(body, allow_nan=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(encoded)))
            self.end_headers()
            self.wfile.write(encoded)

        def do_GET(self):
            if self.path != "/health":
                self.send_error(404)
                return
            with facade.condition:
                e = facade.engine
                encoded = json.dumps({"run_id": e.run_id, "episode_id": e.episode_id,
                                      "contract_version": "0.1", "backend": e.backend}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(encoded)))
            self.end_headers()
            self.wfile.write(encoded)

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server
