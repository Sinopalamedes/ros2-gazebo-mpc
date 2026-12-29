import concurrent.futures
import json
import tempfile
import threading
import unittest
from urllib.request import Request, urlopen

from vehicle_execution.execution.api import Facade, start_server
from vehicle_execution.execution import Execution
from route_fixtures import make_routes
from vehicle_execution.observability.recording import Recorder, replay


class RecordingAndApiTests(unittest.TestCase):
    def test_partial_journal_is_interrupted_never_resumed(self):
        e = Execution(routes=make_routes())
        e.navigate_to("r", e.episode_id, "A")
        with tempfile.TemporaryDirectory() as directory:
            recorder = Recorder(e, directory)
            recorder.append(e.step())
            with (recorder.directory / "trajectory.jsonl").open("a") as stream:
                stream.write('{"partial":')
            result = replay(recorder.directory)
            self.assertEqual(result["state"], "interrupted")
            self.assertFalse(result["motion_resumed"])
            self.assertEqual(result["samples"], 1)

    def test_methods_are_whitelisted(self):
        facade = Facade(Execution(routes=make_routes()))
        for method in ("inject_fault", "step", "__getattribute__"):
            with self.assertRaises(ValueError):
                facade.call(method, {})

    def test_concurrent_replan_repeats_only_once(self):
        engine = Execution(routes=make_routes())
        facade = Facade(engine)
        old = engine.navigate_to("r", engine.episode_id, "A")["action_id"]
        for _ in range(10):
            facade.tick()
        args = {"request_id": "rp", "episode_id": engine.episode_id, "action_id": old}
        with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
            first = pool.submit(facade.call, "request_replan", args)
            second = pool.submit(facade.call, "request_replan", args)
            for _ in range(100):
                facade.tick()
                if first.done() and second.done():
                    break
                threading.Event().wait(0.001)
            self.assertEqual(first.result(timeout=1), second.result(timeout=1))
        self.assertEqual(len(engine.actions), 2)

    def test_http_transport(self):
        engine = Execution(routes=make_routes())
        server = start_server(Facade(engine), 0)
        try:
            address = f"http://127.0.0.1:{server.server_port}"
            with urlopen(address + "/health", timeout=2) as response:
                self.assertEqual(json.load(response)["episode_id"], engine.episode_id)
            body = json.dumps({"method": "observe", "arguments": {"episode_id": engine.episode_id}}).encode()
            with urlopen(Request(address + "/tool", data=body, headers={"Content-Type": "application/json"}), timeout=2) as response:
                self.assertEqual(json.load(response)["result"]["frame_id"], "world")
        finally:
            server.shutdown()
            server.server_close()


if __name__ == "__main__":
    unittest.main()
