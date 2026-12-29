"""Create a small source-only demo bundle with an explicit P1 math snapshot."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
from uuid import uuid4
import zipfile


ROOT = Path(__file__).resolve().parents[1]
P1_FILES = (
    "__init__.py", "control_contract.py", "control/__init__.py", "control/model.py",
    "control/mpc.py", "control/metrics.py", "execution/__init__.py",
    "execution/engine.py", "execution/api.py", "execution/deployment.py", "execution/guarded.py",
)


def build_bundle(destination, source_root=ROOT):
    source_root, destination = Path(source_root).resolve(), Path(destination).resolve()
    if destination.exists():
        raise ValueError("OUTPUT_EXISTS")
    p1 = source_root.parent / "vehicle-execution/src/vehicle_execution"
    if any(not (p1/name).is_file() for name in P1_FILES):
        raise ValueError("P1_MATH_SOURCE_REQUIRED")
    payload = {}
    prefix = "feedback-agent-mvp/vehicle-agent-proposals/feedback-agent/"
    for folder in ("feedback_agent", "tests", "tools"):
        for path in (source_root/folder).rglob("*"):
            if path.is_file() and "__pycache__" not in path.parts and path.suffix in {".py", ".html", ".css", ".js"}:
                payload[prefix+path.relative_to(source_root).as_posix()] = path.read_bytes()
    for name in ("start-demo.cmd", "start-demo.ps1", "QUICKSTART.md", "BASELINE.md"):
        payload[prefix+name] = (source_root/name).read_bytes()
    for name in ("README.md", "curve.json", "blocked-curve.json"):
        path=source_root/"examples/planning"/name
        payload[prefix+"examples/planning/"+name]=path.read_bytes()
    # Standalone bundle entry point; full project history stays in the workspace.
    payload[prefix+"README.md"] = (source_root/"QUICKSTART.md").read_bytes()
    for name in P1_FILES:
        payload["feedback-agent-mvp/vehicle-agent-proposals/vehicle-execution/src/vehicle_execution/"+name] = (p1/name).read_bytes()
    payload["feedback-agent-mvp/vehicle-agent-proposals/vehicle-execution/description/vehicle.urdf"] = (p1.parents[1]/"description/vehicle.urdf").read_bytes()
    payload["feedback-agent-mvp/README.md"] = (
        "# P2 local MVP source delivery\n\n"
        "Enter vehicle-agent-proposals/feedback-agent, then run:\n\n"
        "    python -m feedback_agent.demo --open\n\n"
        "Or double-click start-demo.cmd in that directory. Read QUICKSTART.md for Chinese instructions.\n"
        "Python 3.11+; standard library only. The sibling P1 files are a minimal mathematical snapshot, not ROS.\n"
    ).encode("utf-8")
    manifest = dict(schema_version="demo-source-bundle-1", created_at_utc=datetime.now(timezone.utc).isoformat(),
                    scope="P2 source/tests/UI, eleven P1 mathematical/gateway source files and static URDF; no ROS/credentials/run data",
                    files={name: hashlib.sha256(data).hexdigest() for name, data in sorted(payload.items())})
    payload["feedback-agent-mvp/BUILD_MANIFEST.json"] = (json.dumps(manifest, ensure_ascii=False, indent=2)+"\n").encode("utf-8")
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = destination.with_name(destination.name+".partial-"+uuid4().hex)
    with zipfile.ZipFile(temporary, "x", zipfile.ZIP_DEFLATED) as archive:
        for name, data in sorted(payload.items()):
            archive.writestr(name, data)
    if destination.exists():
        raise ValueError("OUTPUT_EXISTS")
    temporary.rename(destination)
    return dict(path=str(destination), files=len(payload), bytes=destination.stat().st_size,
                sha256=hashlib.sha256(destination.read_bytes()).hexdigest())


def main():
    parser = argparse.ArgumentParser(description="源码演示包，不含历史报告或运行数据")
    parser.add_argument("--output", type=Path, default=Path("dist/feedback-agent-mvp.zip"))
    args = parser.parse_args()
    try:
        print(json.dumps(build_bundle(args.output), ensure_ascii=False, indent=2))
    except (ValueError, OSError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
