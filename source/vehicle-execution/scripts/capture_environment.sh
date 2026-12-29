#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
mkdir -p reports
{
  cat /etc/os-release
  uname -srmo
  python3 --version
  echo "ROS_DISTRO=$ROS_DISTRO"
  command -v ros2
  command -v gz
  gz sim --versions
} > reports/environment.txt
dpkg-query -W -f='${binary:Package}=${Version}\n' > configs/system-packages.lock
python3 - <<'PY'
from pathlib import Path
import json
import subprocess
packages = ['ros-jazzy-ros-base', 'ros-jazzy-ros-gz', 'ros-jazzy-ros-gz-bridge',
            'ros-jazzy-gz-sim-vendor', 'python3']
records=[]
for package in packages:
    version=subprocess.check_output(['dpkg-query','-W','-f=${Version}',package],text=True)
    files=subprocess.check_output(['dpkg-query','-L',package],text=True).splitlines()
    copyrights=[p for p in files if p.endswith('/copyright')]
    tags=set()
    for filename in copyrights:
        text=Path(filename).read_text(encoding='utf-8',errors='replace')
        tags.update(line.partition(':')[2].strip() for line in text.splitlines() if line.startswith('License:'))
    records.append({'package':package,'version':version,'copyright_files':copyrights,'license_tags':sorted(tags),
                    'license_review':'See installed Debian copyright file; not an aggregate redistribution approval'})
Path('reports/dependencies.json').write_text(json.dumps(records,indent=2)+'\n',encoding='utf-8')
PY
