"""Local demo APIs and owned execution; no live ROS, cloud or model calls."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from feedback_agent.demo.backend import LaneReferences, P1Host, ScriptHost, p1_available
from feedback_agent.demo.controller import DemoController, DemoError
from feedback_agent.demo.server import create_server
from feedback_agent.execution.script import ScriptEnvironment


def wait_finished(controller, timeout=12):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        state = controller.snapshot()
        if state["status"] not in {"starting", "running", "cancelling"}:
            return state
        time.sleep(.025)
    raise AssertionError("Demo did not finish within test deadline")


def waiting_script_host(entered, release):
    class WaitingRead(ScriptEnvironment):
        def get_action(self, *args, **kwargs):
            entered.set()
            release.wait(5)
            return super().get_action(*args, **kwargs)
    host = ScriptHost()
    host.environment = WaitingRead()
    return host


class DemoApiTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.controller = DemoController(self.directory.name, backend="script")
        self.server = create_server(self.controller)
        self.thread = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": .02})
        self.thread.start()
        self.url = f"http://127.0.0.1:{self.server.server_port}"
        self.token = self.get("/api/state")["session_token"]

    def tearDown(self):
        self.server.shutdown()
        self.controller.close()
        self.server.server_close()
        self.thread.join(2)
        self.directory.cleanup()

    def get(self, path):
        try:
            with urlopen(self.url+path, timeout=3) as response:
                return json.load(response)
        except HTTPError as error:
            error.close()
            raise

    def post(self, path, payload, *, token=True, extra_headers=None):
        headers = {"Content-Type": "application/json"}
        if token:
            headers["X-Demo-Token"] = self.token
        headers.update(extra_headers or {})
        request = Request(self.url+path, data=json.dumps(payload).encode(), headers=headers)
        try:
            with urlopen(request, timeout=3) as response:
                return response.status, json.load(response)
        except HTTPError as error:
            error.close()
            raise

    def test_assets_are_local_and_state_does_not_auto_start(self):
        for path, expected_type in (("/", "text/html"), ("/app.js", "text/javascript"), ("/style.css", "text/css")):
            with self.subTest(path=path), urlopen(self.url+path) as response:
                self.assertIn(expected_type, response.headers["Content-Type"])
                self.assertTrue(response.read())
                self.assertIn("frame-ancestors 'none'", response.headers["Content-Security-Policy"])
        self.assertEqual(self.get("/api/state")["status"], "idle")
        self.assertEqual(list(Path(self.directory.name).iterdir()), [])

    def test_foreign_origin_missing_token_and_rebinding_host_are_rejected(self):
        payload = dict(task="前往A", scenario="normal")
        for kwargs in ({"token": False}, {"extra_headers": {"Origin": "http://foreign.invalid"}},
                       {"extra_headers": {"Host": "foreign.invalid"}}):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(HTTPError) as error:
                    self.post("/api/run", payload, **kwargs)
                self.assertEqual(error.exception.code, 403)
        self.assertEqual(self.controller.snapshot()["status"], "idle")

    def test_rejected_split_post_body_preserves_http_response(self):
        import socket
        from http.client import HTTPResponse
        body=json.dumps(dict(task='A',scenario='normal')).encode()
        for _ in range(5):
            with socket.create_connection(('127.0.0.1',self.server.server_port),timeout=1) as sock:
                headers=(f'POST /api/run HTTP/1.0\r\nHost: 127.0.0.1:{self.server.server_port}\r\n'
                         f'Origin: http://foreign.invalid\r\nContent-Type: application/json\r\n'
                         f'Content-Length: {len(body)}\r\n\r\n').encode()
                sock.sendall(headers);time.sleep(.02);sock.sendall(body)
                response=HTTPResponse(sock);response.begin()
                self.assertEqual(response.status,403)
                self.assertEqual(json.loads(response.read())['error'],'INVALID_SESSION')
                response.close()
        self.assertEqual(self.controller.snapshot()['status'],'idle')

    def test_reject_slow_body_has_total_deadline(self):
        import socket
        from http.client import HTTPResponse
        stop=threading.Event()
        with socket.create_connection(('127.0.0.1',self.server.server_port),timeout=1.2) as sock:
            head=(f'POST /api/run HTTP/1.0\r\nHost: 127.0.0.1:{self.server.server_port}\r\n'
                  'Content-Length: 4096\r\nContent-Type: application/json\r\n\r\n').encode()
            began=time.monotonic();sock.sendall(head)
            def trickle():
                try:
                    for _ in range(20):
                        sock.sendall(b'x')
                        if stop.wait(.08):break
                except OSError:pass
            thread=threading.Thread(target=trickle,daemon=True);thread.start()
            try:
                response=HTTPResponse(sock);response.begin()
                self.assertEqual(response.status,403);response.read();response.close()
                self.assertLess(time.monotonic()-began,.7)
            finally:stop.set();thread.join(1)
        self.assertEqual(self.controller.snapshot()['status'],'idle')

    def test_invalid_input_and_export_path_cannot_dispatch(self):
        for payload in ({"task": "前往B然后A", "scenario": "normal"},
                        {"task": "删除文件", "scenario": "normal"},
                        {"task": "前往A", "scenario": "normal", "url": "http://elsewhere"}):
            with self.subTest(payload=payload), self.assertRaises(HTTPError) as error:
                self.post("/api/run", payload)
            self.assertEqual(error.exception.code, 400)
        with self.assertRaises(HTTPError) as error:
            self.get("/api/export?kind=../../outside")
        self.assertEqual(error.exception.code, 404)
        self.assertEqual(self.controller.snapshot()["status"], "idle")

    def test_http_start_busy_cancel_and_download_are_real(self):
        entered, release = threading.Event(), threading.Event()
        host = waiting_script_host(entered, release)
        try:
            with patch("feedback_agent.demo.controller.make_host", return_value=host):
                code, body = self.post("/api/run", {"task": "前往A然后B", "scenario": "normal"})
                self.assertEqual(code, 202)
                # An immediate submit/cancel race may correctly be uncertain.
                # This case specifically tests cancellation during a known read.
                self.assertTrue(entered.wait(2))
                with self.assertRaises(HTTPError) as error:
                    self.post("/api/run", {"task": "前往A", "scenario": "normal"})
                self.assertEqual(error.exception.code, 409)
                self.post("/api/cancel", {"run_id": body["run_id"]})
                state = wait_finished(self.controller)
                self.assertEqual(state["status"], "cancelled")
                self.assertTrue(state["stop_verified"])
                with urlopen(self.url+"/api/export?kind=result") as response:
                    result = json.load(response)
                self.assertEqual(result["state"], "cancelled")
                with urlopen(self.url+"/api/export?kind=trace") as response:
                    events = [json.loads(line) for line in response.read().decode().splitlines()]
                self.assertEqual(events[-1]["event"], "cleanup")
        finally:
            release.set()

    def test_run_completion_persists_and_restart_creates_new_episode(self):
        ids, episodes = [], []
        for _ in range(2):
            _, body = self.post("/api/run", {"task": "前往A", "scenario": "normal"})
            ids.append(body["run_id"])
            state = wait_finished(self.controller)
            self.assertEqual(state["status"], "completed")
            self.assertEqual(state["verified"], ["A"])
            episodes.append(state["world"]["observation"]["episode_id"])
            self.assertTrue(state["downloads"]["result"])
        self.assertNotEqual(ids[0], ids[1])
        self.assertNotEqual(episodes[0], episodes[1])
        self.assertEqual(len(list(Path(self.directory.name).glob("*/result.json"))), 2)

    def test_controller_close_cancels_active_run_and_rejects_new_tasks(self):
        entered, release = threading.Event(), threading.Event()
        try:
            with patch("feedback_agent.demo.controller.make_host", return_value=waiting_script_host(entered, release)):
                self.controller.start("前往A然后B", "normal")
                self.assertTrue(entered.wait(2))
                self.controller.close()
                state = self.controller.snapshot()
                self.assertEqual(state["status"], "cancelled")
                self.assertTrue(state["stop_verified"])
                with self.assertRaisesRegex(DemoError, "DEMO_CLOSED"):
                    self.controller.start("前往A", "normal")
        finally:
            release.set()


@unittest.skipUnless(p1_available(), "Sibling P1 mathematical source unavailable")
class DemoP1Tests(unittest.TestCase):
    def run_case(self, scenario, task="前往A"):
        with tempfile.TemporaryDirectory() as directory:
            controller = DemoController(directory, backend="p1", speedup=10)
            try:
                run_id = controller.start(task, scenario)
                state = wait_finished(controller)
                result = json.loads((Path(directory)/run_id/"result.json").read_text(encoding="utf-8"))
                profile = json.loads((Path(directory)/run_id/"profile.json").read_text(encoding="utf-8"))
                self.assertEqual(result["state"], state["status"])
                self.assertEqual(state["world"]["backend"], "p1-mathematical")
                self.assertTrue(profile["source_hashes"])
                self.assertEqual(profile["observation_mode"], "independent-read-only-worker")
                self.assertEqual(profile["policy_mode"], "deterministic-passive-stop")
                self.assertEqual(profile["execution_profile"]["operating_mode"], "guarded-local-math-only")
                self.assertEqual(profile["io_mode"],"five-spawned-http-workers")
                self.assertTrue(all(not item["worker_alive"] for item in result["io_workers"]))
                self.assertFalse(result["state_snapshot"]["collector"]["worker_alive"])
                self.assertEqual(result["state_snapshot"]["environment"]["status"], "unknown")
                return state, result
            finally:
                controller.close()

    def test_real_p1_http_multigoal_has_measured_motion(self):
        state, result = self.run_case("normal", "前往A然后B")
        self.assertEqual(state["status"], "completed", result["reason"])
        self.assertEqual(state["verified"], ["A", "B"])
        self.assertTrue(state["stop_verified"])
        self.assertGreater(state["world"]["observation"]["vehicle_state"]["x_m"], 3.7)
        self.assertGreater(len(state["world"]["trajectory"]), 10)
        plans = [e for e in result['trace'] if e['event'] == 'path_plan']
        self.assertEqual([e['point_id'] for e in plans], ['A', 'B'])
        self.assertGreater(plans[1]['plan']['start_pose'][0], 1.7)
        self.assertTrue(all(e['plan']['validation']['status'] == 'valid' for e in plans))

    def test_owned_no_progress_stops_without_retry(self):
        state, result = self.run_case("recoverable")
        self.assertEqual(state["status"], "failed", result["reason"])
        self.assertEqual(result["recoveries"], 0)
        self.assertTrue(any(e["event"] == "passive_decision" and e["decision"] == "STOP_TASK" for e in result["trace"]))

    def test_permanent_condition_exits_and_stops(self):
        state, result = self.run_case("unrecoverable")
        self.assertEqual(state["status"], "failed", result["reason"])
        self.assertEqual(result["reason"], "ACTION_FAILED")
        self.assertTrue(state["stop_verified"])

    def test_stale_condition_never_claims_stopped_or_completed(self):
        state, result = self.run_case("stale")
        self.assertEqual(state["status"], "failed")
        self.assertEqual(result["reason"], "STOP_UNVERIFIED")
        self.assertFalse(state["stop_verified"])
        self.assertFalse(any(e["event"] == "intent" for e in result["trace"]))

    def test_source_change_requires_restart_before_new_engine_is_created(self):
        host = P1Host(speedup=10)
        host.close()
        with patch("feedback_agent.demo.backend._source_fingerprints", return_value={"changed": "digest"}):
            with self.assertRaisesRegex(ValueError, "P1_SOURCE_CHANGED_RESTART_DEMO"):
                P1Host(speedup=10)


class DemoLauncherTests(unittest.TestCase):
    def test_lane_reference_only_generates_checked_forward_straight_segments(self):
        references = LaneReferences()
        observation = dict(validity="valid", frame_id="world",
                           vehicle_state=dict(x_m=1.85, y_m=0, yaw_rad=0))
        points = references.reference("B", observation)
        self.assertEqual(points[0], [1.85, 0])
        self.assertEqual(points[-1], [4, 0])
        self.assertTrue(all(0 < b[0]-a[0] <= .100001 for a,b in zip(points,points[1:])))
        for field, value in (("x_m", 5), ("y_m", 1), ("yaw_rad", .5)):
            invalid = dict(observation, vehicle_state=dict(observation["vehicle_state"], **{field:value}))
            with self.subTest(field=field), self.assertRaises(ValueError):
                references.reference("B", invalid)

    def test_invalid_server_options_do_not_start_a_service(self):
        for args in (("--max-seconds", "0"), ("--speedup", "nan"), ("--port", "65536")):
            result = subprocess.run([sys.executable, "-m", "feedback_agent.demo", *args], capture_output=True, timeout=5)
            self.assertEqual(result.returncode, 2)

    def test_service_lifetime_exits_cleanly(self):
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run([sys.executable, "-m", "feedback_agent.demo", "--backend", "script",
                                     "--max-seconds", "1", "--run-dir", directory], capture_output=True,
                                    text=True, timeout=5)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertTrue(json.loads(result.stdout.splitlines()[0])["url"].startswith("http://127.0.0.1:"))
