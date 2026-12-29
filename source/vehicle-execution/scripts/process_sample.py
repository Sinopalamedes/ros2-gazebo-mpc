"""Linux main-thread scheduling evidence; no environment or arbitrary process dump."""
from pathlib import Path


def sample_main_thread(pid,proc=Path('/proc')):
    directory=proc/str(pid)
    try:
        # comm may contain spaces or parentheses; fields begin after the final ') '.
        fields=(directory/'stat').read_text().rpartition(') ')[2].split()
        scheduling=[int(s) for s in (directory/'schedstat').read_text().split()]
        if len(scheduling)!=3:raise ValueError('invalid schedstat')
        return dict(pid=pid,state=fields[0],user_ticks=int(fields[11]),system_ticks=int(fields[12]),
                    cpu_runtime_ns=scheduling[0],run_queue_wait_ns=scheduling[1],timeslices=scheduling[2],
                    wait_channel=(directory/'wchan').read_text().strip())
    except (OSError,ValueError,IndexError) as error:
        return dict(pid=pid,sample_error=type(error).__name__)


def find_mpc_child(parent,proc=Path('/proc')):
    try:
        children=(proc/str(parent)/'task'/str(parent)/'children').read_text().split()
        for value in children:
            pid=int(value)
            command=(proc/value/'cmdline').read_bytes().split(b'\0')
            if b'vehicle_execution.ros.mpc_node' in command or any(c.endswith(b'/vehicle-mpc-node') for c in command):
                return pid
    except (OSError,ValueError):pass
    return None
