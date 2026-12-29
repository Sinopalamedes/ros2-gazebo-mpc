"""Bounded cleanup of this launch's tagged Linux processes, never by name."""
import argparse
import json
import os
from pathlib import Path
import signal
import time


def owned_processes(identity, excluded):
    found = []
    needle = ('VEHICLE_LAUNCH_ID=' + identity).encode()
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit() or int(entry.name) in excluded:
            continue
        try:
            environment = (entry / 'environ').read_bytes().split(b'\0')
            if needle in environment:
                found.append(int(entry.name))
        except (OSError, ProcessLookupError):
            continue
    return found


def cleanup(identity, excluded):
    if not identity.startswith('launch-') or not identity[7:].isalnum():
        raise ValueError('Invalid launch identity')
    for sig, timeout in ((signal.SIGINT, 2.0), (signal.SIGTERM, 1.0), (signal.SIGKILL, 1.0)):
        targets = owned_processes(identity, excluded)
        for pid in targets:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not owned_processes(identity, excluded):
                return []
            time.sleep(0.05)
    return owned_processes(identity, excluded)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--launch-id', required=True)
    parser.add_argument('--exclude', type=int, required=True)
    args = parser.parse_args()
    remaining = cleanup(args.launch_id, {os.getpid(), args.exclude})
    print(json.dumps(dict(launch_id=args.launch_id, remaining_pids=remaining)))
    raise SystemExit(1 if remaining else 0)
