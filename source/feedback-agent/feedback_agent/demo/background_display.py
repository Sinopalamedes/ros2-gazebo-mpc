"""Owned virtual X server: real GUI rendering without WSL desktop windows."""
from contextlib import contextmanager
import os
from pathlib import Path
import ctypes
import subprocess
import time


def display_environment(display):
    environment=os.environ.copy()
    environment.update(DISPLAY=display,QT_QPA_PLATFORM='xcb')
    environment.pop('WAYLAND_DISPLAY',None)
    return environment


@contextmanager
def background_display(directory):
    import fcntl
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
    processes=[];previous=os.environ.copy()
    lock=None
    try:
        for number in range(90,190):
            candidate=open('/tmp/project01-display-'+str(number)+'.lock','a')
            try:fcntl.flock(candidate,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:candidate.close();continue
            if Path('/tmp/.X'+str(number)+'-lock').exists():candidate.close();continue
            lock=candidate;break
        if lock is None:raise RuntimeError('NO_BACKGROUND_DISPLAY_SLOT')
        display=':'+str(number)
        with (directory/'display.log').open('x') as log:
            server=subprocess.Popen(['Xvfb',display,'-screen','0','1920x1080x24',
                                     '-nolisten','tcp','-ac','+extension','COMPOSITE'],
                                    stdout=log,stderr=subprocess.STDOUT)
            processes.append(server)
            x=ctypes.CDLL('libX11.so.6');x.XOpenDisplay.argtypes=[ctypes.c_char_p];x.XOpenDisplay.restype=ctypes.c_void_p
            x.XCloseDisplay.argtypes=[ctypes.c_void_p]
            deadline=time.monotonic()+15
            while time.monotonic()<deadline:
                if server.poll() is not None:raise RuntimeError('BACKGROUND_DISPLAY_FAILED')
                connection=x.XOpenDisplay(display.encode())
                if connection:x.XCloseDisplay(connection);break
                time.sleep(.1)
            else:raise RuntimeError('BACKGROUND_DISPLAY_TIMEOUT')
            environment=display_environment(display)
            os.environ.clear();os.environ.update(environment)
            compositor=subprocess.Popen(['xcompmgr','-a'],stdout=log,stderr=subprocess.STDOUT)
            processes.append(compositor)
            yield display
    finally:
        os.environ.clear();os.environ.update(previous)
        for process in reversed(processes):
            if process.poll() is None:
                process.terminate()
                try:process.wait(timeout=3)
                except subprocess.TimeoutExpired:process.kill();process.wait(timeout=3)
        if lock is not None:lock.close()
