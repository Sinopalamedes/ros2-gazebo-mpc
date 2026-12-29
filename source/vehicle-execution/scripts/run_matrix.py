"""Sequential real Gazebo regression runner; retains failures and raw output."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser()
    parser.add_argument("--cases", nargs="+", default=["normal_A", "normal_B", "normal_C", "cancel", "timeout", "blocked", "no_progress", "invalid_observation", "solver_failed"])
    parser.add_argument("--label", default=time.strftime("%Y%m%d-%H%M%S", time.gmtime()))
    parser.add_argument('--controller', choices=['baseline', 'qp'], default='baseline')
    args = parser.parse_args()
    known = {"normal_A", "normal_B", "normal_C", "cancel", "timeout", "blocked", "no_progress", "invalid_observation", "solver_failed", "probe", "probe_step"}
    if any(case not in known for case in args.cases):
        parser.error("unknown case")
    directory = root / "reports" / args.label
    directory.mkdir(parents=True, exist_ok=False)
    results = []
    for case in args.cases:
        command = ["bash", str(root / "scripts/run_gazebo.sh"), '--controller', args.controller]
        environment = os.environ.copy()
        if case.startswith("probe"):
            command += ["--probe"]
            if case == "probe_step":
                environment["VEHICLE_STEP_SIZE"] = "0.002"
        elif case.startswith("normal_"):
            command += ["--target", case[-1]]
        else:
            command += ["--scenario", case]
        print(f"START {case}", flush=True)
        started = time.monotonic()
        process = subprocess.Popen(command, cwd=root, env=environment, stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT, text=True, start_new_session=True)
        try:
            output, _ = process.communicate(timeout=210)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                output, _ = process.communicate(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                output, _ = process.communicate()
        (directory / f"{case}.log").write_text(output, encoding="utf-8")
        run_dirs = [line.split("RUN_DIR=",1)[1] for line in output.splitlines() if line.startswith("RUN_DIR=")]
        result = {"case": case, "exit_code": process.returncode,
                  "duration_s": time.monotonic()-started, "run_dir": run_dirs[-1] if run_dirs else None}
        if result["run_dir"]:
            report = root / result["run_dir"] / "report.json"
            if report.exists():
                result["report"] = json.loads(report.read_text())
        results.append(result)
        (directory / "matrix.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
        print(json.dumps(result), flush=True)
    raise SystemExit(1 if any(result["exit_code"] != 0 for result in results) else 0)


if __name__ == "__main__":
    main()
