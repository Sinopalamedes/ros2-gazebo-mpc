"""Portable test runner with exact process status and UTF-8 evidence."""
from pathlib import Path
import platform
import subprocess
import sys


root = Path(__file__).resolve().parents[1]
import os
environment = os.environ.copy()
environment["PYTHONPATH"] = str(root / "src") + (os.pathsep + environment["PYTHONPATH"] if environment.get("PYTHONPATH") else "")
result = subprocess.run([sys.executable, "-m", "unittest", "discover", "-s", "tests", "-v"],
                        cwd=root, env=environment, capture_output=True, text=True)
output = result.stdout + result.stderr
destination = root / "reports" / f"unit-tests-{platform.system().lower()}.txt"
destination.parent.mkdir(exist_ok=True)
destination.write_text(f"Python: {sys.version}\nExit code: {result.returncode}\n" + output, encoding="utf-8")
print(output)
raise SystemExit(result.returncode)
