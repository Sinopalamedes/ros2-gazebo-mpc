"""Consumer integration with real P1 Python code, not ROS/Gazebo acceptance.

The test owns a separate mathematical engine and never touches live instances.
"""
import json
from pathlib import Path
import sys
import subprocess
import tempfile
import threading
import unittest
from feedback_agent.core import parse_task, run, RulePolicy, Budget
from feedback_agent.execution.p1 import P1Adapter
from feedback_agent.execution.transport import HttpTransport
from feedback_agent.planning.reference import ReferenceCatalog
from feedback_agent.decision.baseline import run_baseline, SupervisorConfig

P1_SOURCE = Path(__file__).resolve().parents[2] / "vehicle-execution/src"
if P1_SOURCE.is_dir():
    sys.path.insert(0, str(P1_SOURCE))
    from vehicle_execution.execution import Execution
    from vehicle_execution.execution.api import Facade, start_server


@unittest.skipUnless(P1_SOURCE.is_dir(), "Sibling P1 source unavailable; integration not verified")
class P1IntegrationTests(unittest.TestCase):
    def test_m0_two_targets_over_real_http_provider(self):
        engine = Execution(targets={"A": (1.0, 0.0), "B": (2.0, 0.0)})
        facade = Facade(engine)
        server = start_server(facade, 0)
        stopped = threading.Event()
        def advance():
            while not stopped.is_set():
                facade.tick()
                stopped.wait(.001)
        thread = threading.Thread(target=advance)
        thread.start()
        try:
            references = ReferenceCatalog({
                "A": [[i/10, 0] for i in range(11)],
                "B": [[1+i/10, 0] for i in range(11)],
            })
            adapter = P1Adapter(HttpTransport(f"http://127.0.0.1:{server.server_port}"), references,
                                poll_interval_s=.001, stop_timeout_s=1)
            result = run_baseline(parse_task("前往A然后B"), adapter,
                                  Budget(steps=300, calls=2, seconds=8),
                                  config=SupervisorConfig(poll_interval_s=.001))
            self.assertEqual(result["state"], "completed", result["reason"])
            self.assertEqual(result["verified"], ["A", "B"])
            self.assertTrue(result["stop_verified"])
            self.assertEqual(len(engine.actions), 2)
            self.assertTrue(all(a["state"] == "succeeded" for a in engine.actions.values()))
            transitions = [e["transition"] for e in result["trace"] if e["event"] == "transition"]
            self.assertEqual([t["point_id"] for t in transitions if t["tool"] == "navigate_to"], ["A", "B"])
        finally:
            stopped.set()
            thread.join(2)
            facade.close()
            server.shutdown()
            server.server_close()

    def test_cli_full_motion_over_real_http_provider(self):
        engine = Execution(targets={"A": (1.0, 0.0)})
        facade = Facade(engine)
        server = start_server(facade, 0)
        stopped = threading.Event()
        def advance():
            while not stopped.is_set():
                facade.tick()
                stopped.wait(.001)
        thread = threading.Thread(target=advance)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                reference = root / "references.json"
                output = root / "result.json"
                reference.write_text(json.dumps({"frame_id": "world", "routes": {
                    "A": [[i / 10, 0] for i in range(11)]}}), encoding="utf-8")
                result = subprocess.run([
                    sys.executable, "-m", "feedback_agent", "--p1-url",
                    f"http://127.0.0.1:{server.server_port}", "--references", str(reference),
                    "--steps", "200", "--calls", "200", "--seconds", "8", "--poll-interval", ".01",
                    "--journal", str(root / "trace.jsonl"), "--output", str(output)],
                    capture_output=True, text=True, timeout=10)
                self.assertEqual(result.returncode, 0, result.stderr)
                report = json.loads(output.read_text(encoding="utf-8"))
                self.assertEqual(report["state"], "completed", report["reason"])
                self.assertTrue(report["trace"][-1]["stop_verified"])
                self.assertEqual(len(engine.actions), 1)
        finally:
            stopped.set()
            thread.join(timeout=2)
            facade.close()
            server.shutdown()
            server.server_close()

    def test_real_engine_follow_path_and_stop(self):
        engine = Execution(targets={"A": (1.0, 0.0)})
        facade = Facade(engine)
        tools = []
        def call(tool, args):
            # Explicitly advance this test's own development plant, never a ROS backend.
            for _ in range(5):
                facade.tick()
            tools.append(tool)
            return facade.call(tool, args)
        identity = dict(run_id=engine.run_id, episode_id=engine.episode_id, contract_version="0.1")
        references = ReferenceCatalog({"A": [[i / 10, 0] for i in range(11)]})
        env = P1Adapter(call, references, identity=identity, poll_interval_s=.001, stop_timeout_s=1)
        result = run(parse_task("前往A"), env, RulePolicy(), Budget(steps=100, calls=100, seconds=5))
        self.assertEqual(result["state"], "completed", result["reason"])
        self.assertTrue(result["trace"][-1]["stop_verified"])
        self.assertIn("follow_path", tools)
        self.assertNotIn("navigate_to", tools)
        self.assertEqual(len(engine.actions), 1)

    def test_real_http_health_and_tool_envelope(self):
        engine = Execution()
        facade = Facade(engine)
        server = start_server(facade, 0)
        try:
            transport = HttpTransport(f"http://127.0.0.1:{server.server_port}", timeout_s=1)
            self.assertEqual(transport.health()["episode_id"], engine.episode_id)
            env = P1Adapter(transport)
            self.assertEqual(env.observe(env.episode_id)["frame_id"], "world")
            with self.assertRaisesRegex(ValueError, "REFERENCE_REQUIRED"):
                env.execute("navigate_to", {"point_id": "A"}, "r1")
            self.assertEqual(engine.actions, {})
        finally:
            facade.close()
            server.shutdown()
            server.server_close()
