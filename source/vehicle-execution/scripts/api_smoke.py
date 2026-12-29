"""Exercise the actual Gazebo-backed HTTP facade; no simulated tool responses."""
import concurrent.futures
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser()
    parser.add_argument("--label", default="api-gazebo")
    parser.add_argument("--external-reference", action="store_true", help="Exercise follow_path via real HTTP")
    parser.add_argument('--controller', choices=['baseline', 'qp'], default='baseline')
    args = parser.parse_args()
    directory = root / "reports" / args.label
    directory.mkdir(parents=True, exist_ok=False)
    address = "http://127.0.0.1:18765"
    checks = []

    def call(method, arguments, error=None):
        body = json.dumps({"method": method, "arguments": arguments}).encode()
        try:
            with urlopen(Request(address+"/tool", data=body, headers={"Content-Type": "application/json"}), timeout=15) as response:
                result = json.load(response)["result"]
        except HTTPError as failure:
            result = json.load(failure)
            if error is None or error not in result.get("error", ""):
                raise
        else:
            if error is not None:
                raise AssertionError(f"Expected rejection {error}")
        checks.append({"method": method, "result": result})
        return result

    def wait_action(episode, action_id, terminal, timeout=60):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            status = call("get_action", {"episode_id": episode, "action_id": action_id})
            if status["state"] == terminal:
                return status
            if status["state"] in {"failed", "timed_out", "cancelled", "succeeded"}:
                raise AssertionError(status)
            time.sleep(0.1)
        raise TimeoutError("terminal state not observed")

    succeeded = False
    with (directory / "runner.log").open("w", encoding="utf-8") as log:
        process = subprocess.Popen(["bash", str(root/"scripts/run_gazebo.sh"), '--controller', args.controller, "--serve", "--port", "18765"],
                                   cwd=root, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            deadline = time.monotonic()+20
            while True:
                try:
                    with urlopen(address+"/health", timeout=1) as response:
                        identity = json.load(response)
                    episode = identity["episode_id"]
                    if call("observe", {"episode_id": episode})["validity"] == "valid":
                        break
                except (URLError, TimeoutError):
                    pass
                if time.monotonic() > deadline:
                    raise TimeoutError("Gazebo API not ready")
                time.sleep(0.1)
            nav = {"request_id": "api-nav", "episode_id": episode, "point_id": "A"}
            navigation_method = 'navigate_to'
            if args.external_reference:
                from generate_test_routes import make_routes
                nav.update(points=make_routes()['A'], frame_id='world')
                navigation_method = 'follow_path'
            first = call(navigation_method, nav)
            assert call(navigation_method, nav) == first
            call(navigation_method, dict(nav, point_id="B"), "REQUEST_CONFLICT")
            call(navigation_method, dict(nav, request_id="busy"), "BUSY")
            call("observe", {"episode_id": "old-episode"}, "INVALID_ARGUMENT")
            call("inject_fault", {}, "INVALID_ARGUMENT")
            time.sleep(1)
            args = {"request_id": "api-replan", "episode_id": episode, "action_id": first["action_id"]}
            with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
                one = pool.submit(call, "request_replan", args)
                two = pool.submit(call, "request_replan", args)
                new = one.result(timeout=15)
                assert two.result(timeout=15) == new
            assert call("get_action", {"episode_id": episode, "action_id": first["action_id"]})["state"] == "cancelled"
            time.sleep(1)
            cancellation = call("cancel_action", {"request_id": "api-cancel", "episode_id": episode, "action_id": new["action_id"]})
            assert cancellation["state"] == "cancel_requested"
            wait_action(episode, new["action_id"], "cancelled")
            assert call("observe", {"episode_id": episode})["vehicle_state"]["speed_mps"] <= 0.05
            assert not call("finish_task", {"episode_id": episode, "task_id": "visit_A"})["verified"]
            final = call("navigate_to", {"request_id": "api-final", "episode_id": episode, "point_id": "A"})
            status = wait_action(episode, final["action_id"], "succeeded")
            assert status["goal_verified"]
            # A late cancel must preserve the unique successful terminal state.
            late = call("cancel_action", {"request_id": "api-late", "episode_id": episode, "action_id": final["action_id"]})
            assert late["state"] == "succeeded"
            assert call("finish_task", {"episode_id": episode, "task_id": "visit_A"})["verified"]
            assert call("inspect_checkpoint", {"episode_id": episode, "point_id": "A"})["result"] == "verified"
            call("stop_vehicle", {"request_id": "api-stop", "episode_id": episode})
            succeeded = True
        finally:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5)
            (directory / "report.json").write_text(json.dumps({"passed": succeeded, "checks": checks}, indent=2), encoding="utf-8")
    print(json.dumps({"passed": succeeded, "recorded_calls": len(checks), "report": str(directory/"report.json")}))


if __name__ == "__main__":
    main()
