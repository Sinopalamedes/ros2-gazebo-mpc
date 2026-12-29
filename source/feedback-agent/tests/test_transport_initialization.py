from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
import time
import unittest

from feedback_agent.execution.process_transport import ProcessTransport
from feedback_agent.execution.protocol import ExecutionError


class InitializationTests(unittest.TestCase):
    def test_initialization_sends_no_http_and_does_not_extend_request_timeout(self):
        entered, release = threading.Event(), threading.Event()
        requests = []
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args): pass
            def do_GET(self):
                requests.append(self.path); entered.set(); release.wait(3)
                try:
                    self.send_response(200); self.end_headers(); self.wfile.write(b'{}')
                except OSError: pass
        server = ThreadingHTTPServer(('127.0.0.1', 0), Handler); server.daemon_threads = True
        thread = threading.Thread(target=server.serve_forever, daemon=True); thread.start()
        client = ProcessTransport(f'http://127.0.0.1:{server.server_port}', timeout_s=.15)
        try:
            client.initialize(startup_timeout_s=10)
            self.assertEqual(requests, [])
            self.assertEqual(client.timeout_s, .15)
            begin = time.monotonic()
            with self.assertRaises(ExecutionError): client.health()
            self.assertLess(time.monotonic() - begin, 2)
            self.assertTrue(entered.is_set()); self.assertEqual(len(requests), 1)
        finally:
            client.close(); release.set(); server.shutdown(); server.server_close(); thread.join(2)

    def test_failed_startup_reaps_worker_before_any_request(self):
        client = ProcessTransport('http://127.0.0.1:1', timeout_s=1)
        try:
            with self.assertRaises(ExecutionError): client.initialize(startup_timeout_s=.000001)
            self.assertFalse(client.snapshot()['worker_alive'])
            self.assertEqual(client.snapshot()['calls'], 0)
        finally: client.close()
