"""Fixed three default A runs with bounded main-thread sampling. No retries."""
from collections import deque
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
from process_sample import sample_main_thread,find_mpc_child

root=Path(__file__).resolve().parents[1]
out=root/'reports/python-closeout-20261026-diagnostic'
out.mkdir(exist_ok=False)
results=[]
for index in range(3):
    stopped=threading.Event();samples=deque(maxlen=15000)
    process=subprocess.Popen(['bash','scripts/run_python_baseline.sh','--target','A'],cwd=root,
        env=dict(os.environ,ROS_DOMAIN_ID='90'),start_new_session=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    def sample():
        pid=None
        while not stopped.is_set():
            if pid is None:pid=find_mpc_child(process.pid)
            if pid is not None:samples.append(dict(monotonic_s=time.monotonic(),thread=sample_main_thread(pid)))
            stopped.wait(.02)
    thread=threading.Thread(target=sample);thread.start()
    try:
        try:output,_=process.communicate(timeout=210)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGTERM)
            try:output,_=process.communicate(timeout=12)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);output,_=process.communicate()
    finally:stopped.set();thread.join(timeout=2)
    (out/f'{index+1}.log').write_text(output)
    (out/f'{index+1}-samples.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in samples))
    runs=[s.split('=',1)[1] for s in output.splitlines() if s.startswith('RUN_DIR=')]
    record=dict(index=index+1,exit_code=process.returncode,run_dir=runs[-1] if runs else None,sampler_joined=not thread.is_alive())
    results.append(record);(out/'results.json').write_text(json.dumps(results,indent=2));print(json.dumps(record),flush=True)
