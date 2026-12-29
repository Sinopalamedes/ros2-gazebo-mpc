"""Small loopback-only UI/API for the owned demonstration controller."""
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import secrets
import time
from urllib.parse import urlsplit, parse_qs

from .controller import DemoError


ASSETS = {"/": ("index.html", "text/html; charset=utf-8"),
          "/app.js": ("app.js", "text/javascript; charset=utf-8"),
          "/style.css": ("style.css", "text/css; charset=utf-8")}


def create_server(controller, port=0):
    token = secrets.token_urlsafe(24)
    assets = Path(__file__).with_name("static")

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _trusted(self):
            allowed = {f"127.0.0.1:{self.server.server_port}", f"localhost:{self.server.server_port}"}
            return self.headers.get("Host") in allowed

        def _send(self, code, body, content_type="application/json; charset=utf-8", filename=None):
            if not isinstance(body, bytes):
                body = json.dumps(body, ensure_ascii=False, allow_nan=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Referrer-Policy", "same-origin")
            self.send_header("Content-Security-Policy", "default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; img-src 'self' data:; frame-ancestors 'none'; base-uri 'none'")
            if filename:
                self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def _reject_post(self, error):
            # A close with unread POST bytes can reset TCP before the client
            # reads the 403. Discard only a bounded small body, never parse it
            # or dispatch it; an incomplete body cannot hold rejection forever.
            self.close_connection = True
            previous_timeout = self.connection.gettimeout()
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if 0 < size <= 4096:
                    deadline = time.monotonic() + .25
                    remaining = size
                    while remaining:
                        allowance = deadline - time.monotonic()
                        if allowance <= 0:
                            break
                        self.connection.settimeout(allowance)
                        chunk = self.rfile.read1(remaining)
                        if not chunk:
                            break
                        remaining -= len(chunk)
            except (ValueError, OSError):
                pass
            finally:
                self.connection.settimeout(previous_timeout)
            return self._send(403, {'error': error})

        def do_GET(self):
            if not self._trusted():
                return self._send(403, {"error": "LOCAL_HOST_REQUIRED"})
            parts = urlsplit(self.path)
            if parts.path in ASSETS:
                name, content_type = ASSETS[parts.path]
                return self._send(200, (assets/name).read_bytes(), content_type)
            if parts.path == "/api/state":
                return self._send(200, dict(controller.snapshot(), session_token=token))
            if parts.path == "/api/export":
                try:
                    query = parse_qs(parts.query, max_num_fields=2)
                    kind = query.get("kind", [""])[0]
                    if kind not in {"trace", "result", "profile"}:
                        raise DemoError("INVALID_ARTIFACT")
                    data, filename = controller.download(kind)
                    return self._send(200, data, "application/octet-stream", filename)
                except ValueError:
                    return self._send(404, {"error": "ARTIFACT_NOT_READY"})
            self._send(404, {"error": "NOT_FOUND"})

        def do_POST(self):
            if not self._trusted():
                return self._reject_post("LOCAL_HOST_REQUIRED")
            origin = self.headers.get("Origin")
            origins = {f"http://127.0.0.1:{self.server.server_port}", f"http://localhost:{self.server.server_port}"}
            if (origin is not None and origin not in origins) or not secrets.compare_digest(self.headers.get("X-Demo-Token", ""), token):
                return self._reject_post("INVALID_SESSION")
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 4096 or self.headers.get("Content-Type", "").split(";")[0] != "application/json":
                    raise ValueError()
                value = json.loads(self.rfile.read(size))
                if self.path == "/api/run" and isinstance(value, dict) and set(value) == {"task", "scenario"}:
                    return self._send(202, {"run_id": controller.start(value["task"], value["scenario"])})
                if self.path == "/api/cancel" and isinstance(value, dict) and set(value) == {"run_id"}:
                    controller.cancel(value["run_id"])
                    return self._send(202, {"cancel_requested": True})
                raise ValueError()
            except DemoError as error:
                return self._send(409 if str(error) in {"DEMO_BUSY", "NO_MATCHING_ACTIVE_RUN"} else 400, {"error": str(error)})
            except (ValueError, TypeError, UnicodeError):
                return self._send(400, {"error": "INVALID_REQUEST"})
            except Exception:
                return self._send(500, {"error": "DEMO_REQUEST_FAILED"})

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.daemon_threads = True
    return server
