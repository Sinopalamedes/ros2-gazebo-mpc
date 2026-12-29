"""Build evidence summary and exported engineering plot from actual runs."""
import json
import math
from pathlib import Path
import sys

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "src"))
from vehicle_execution.control import Config, State
from generate_test_routes import plan

initial_folder = "final-gazebo" if (root / "reports/final-gazebo/matrix.json").exists() else "initial-gazebo"
repeat_folder = "repeat-final-gazebo" if (root / "reports/repeat-final-gazebo/matrix.json").exists() else "repeat-gazebo"
initial = json.loads((root / f"reports/{initial_folder}/matrix.json").read_text())
repeat = json.loads((root / f"reports/{repeat_folder}/matrix.json").read_text())
by_case = {row["case"]: row for row in initial}
deltas = {}
source_matches = {}
for row in repeat:
    if row["case"] in by_case and "report" in row:
        old = by_case[row["case"]]["report"]["final_state"]
        new = row["report"]["final_state"]
        deltas[row["case"]] = math.hypot(new["x_m"]-old["x_m"], new["y_m"]-old["y_m"])
        one = json.loads((root/by_case[row["case"]]["run_dir"]/"manifest.json").read_text())
        two = json.loads((root/row["run_dir"]/"manifest.json").read_text())
        source_matches[row["case"]] = one["source_sha256"] == two["source_sha256"]
probes = {}
for name in ("probe", "probe_step"):
    text = (root / "reports/repeat-gazebo" / f"{name}.log").read_text()
    decoded, _ = json.JSONDecoder().raw_decode(text[text.index('{'):])
    probes[name] = decoded
summary = {"acceptance_baseline": "candidate_not_frozen", "gazebo_initial": initial,
           "gazebo_repeat": repeat, "repeat_final_position_delta_m": deltas, "basic_motion_probes": probes,
           "repeat_source_sha256_matches": source_matches,
           "not_verified": ["FPD frozen independent acceptance", "CT-06 P2 consumer", "hardware", "fresh OS reinstall", "natural solver failure"]}
api = root / "reports/api-final-gazebo/report.json"
if not api.exists():
    api = root / "reports/api-gazebo/report.json"
if api.exists():
    report = json.loads(api.read_text())
    summary["gazebo_http_api"] = {"passed": report["passed"], "calls": len(report["checks"]), "report": str(api.relative_to(root))}
(root / "reports/validation.json").write_text(json.dumps(summary, indent=2)+'\n', encoding="utf-8")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, axes = plt.subplots(1, 2, figsize=(12, 5), constrained_layout=True)
targets = {"A": (5, 0), "B": (5, 2), "C": (3, 3)}
for target, color in zip(targets, ("#2563eb", "#059669", "#dc2626")):
    run = by_case[f"normal_{target}"]
    rows = [json.loads(line) for line in (root/run["run_dir"]/"trajectory.jsonl").read_text().splitlines()]
    states = [row["observation"]["vehicle_state"] for row in rows]
    points = plan(State(), targets[target], Config())
    axes[0].plot([p[0] for p in points], [p[1] for p in points], '--', color=color, alpha=0.5)
    axes[0].plot([s["x_m"] for s in states], [s["y_m"] for s in states], color=color, label=f"Gazebo {target}")
    axes[0].scatter(*targets[target], color=color, marker='x', s=70)
    axes[1].plot([row["observation"]["sim_time_s"] for row in rows], [s["speed_mps"] for s in states], color=color, label=target)
axes[0].set(xlabel="World x / m", ylabel="World y / m", title="Independent Gazebo odometry vs planned path")
axes[0].axis("equal")
axes[1].set(xlabel="Simulation time / s", ylabel="Measured speed / m/s", title="Normal task speed and verified stop")
for ax in axes:
    ax.grid(alpha=0.2)
    ax.legend()
fig.savefig(root / "reports/trajectories.png", dpi=160)
print(json.dumps({"repeat_deltas_m": deltas, "probes": probes, "api": summary.get("gazebo_http_api")}, indent=2))
