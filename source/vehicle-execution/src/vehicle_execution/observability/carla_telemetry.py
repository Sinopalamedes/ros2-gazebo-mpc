"""Read-only CARLA telemetry transport, independent of ROS and control."""
import json
import math
from pathlib import Path
import queue
import threading


class TelemetryWriter:
    def __init__(self, path):
        self.handle=Path(path).open('xb')
        self.queue=queue.Queue(maxsize=128)
        self.dropped=0
        self.errors=[]
        self.terminal_data=None
        self.thread=threading.Thread(target=self._write,daemon=True)
        self.thread.start()

    def __call__(self, event):
        data=(json.dumps(event,allow_nan=False)+'\n').encode('utf-8')
        if event.get('kind')=='result':
            self.terminal_data=data
            return True
        try:
            self.queue.put_nowait(data)
            return True
        except queue.Full:
            self.dropped+=1
            return False

    def _write(self):
        try:
            while True:
                data=self.queue.get()
                if data is None:
                    if self.terminal_data is not None:
                        self.handle.write(self.terminal_data)
                        self.handle.flush()
                    break
                self.handle.write(data)
                self.handle.flush()
        except Exception as exc:
            self.errors.append(str(exc))
        finally:
            self.handle.close()

    def close(self):
        if not self.thread.is_alive():return not self.errors
        try:
            self.queue.put(None,timeout=2.)
        except queue.Full:
            self.errors.append('TELEMETRY_CLOSE_QUEUE_TIMEOUT')
            return False
        self.thread.join(2.)
        if self.thread.is_alive():self.errors.append('TELEMETRY_CLOSE_TIMEOUT')
        return not self.errors and not self.thread.is_alive()


class JsonTail:
    def __init__(self,path):
        self.path=Path(path)
        self.offset=0
        self.rejected=0
        self.discarding=False

    def poll(self):
        if not self.path.exists():return []
        packets=[]
        with self.path.open('rb') as handle:
            handle.seek(self.offset)
            for _ in range(100):
                line=handle.readline(2*1024*1024+1)
                if not line:break
                if self.discarding:
                    self.offset=handle.tell()
                    self.discarding=not line.endswith(b'\n')
                    continue
                if len(line)>2*1024*1024:
                    self.rejected+=1
                    self.offset=handle.tell()
                    self.discarding=not line.endswith(b'\n')
                    continue
                if not line.endswith(b'\n'):break
                self.offset=handle.tell()
                try:
                    packet=json.loads(line)
                    if not isinstance(packet,dict):raise ValueError('EXPECTED_OBJECT')
                    packets.append(packet)
                except (ValueError,UnicodeError):
                    self.rejected+=1
        return packets


class TelemetryState:
    def __init__(self):
        self.reference=None
        self.latest=None
        self.terminal=None
        self.last_frame=-1
        self.last_sim=-1.

    def accept(self,event):
        kind=event.get('kind')
        identity=tuple(event.get(k) for k in ('run_id','episode_id','action_id'))
        if not all(isinstance(value,str) and 0<len(value)<=128 for value in identity):
            raise ValueError('INVALID_IDENTITY')
        if kind=='reference':
            points=event.get('points',[])
            if event.get('frame_id')!='world' or not 2<=len(points)<=5000:
                raise ValueError('INVALID_REFERENCE')
            if any(len(p)!=2 or any(isinstance(v,bool) or not math.isfinite(v) for v in p) for p in points):
                raise ValueError('INVALID_REFERENCE_POINT')
            self.reference=event
            self.latest=self.terminal=None
            self.last_frame=-1
            self.last_sim=-1.
            return kind
        if self.reference is None or identity!=tuple(self.reference[k] for k in ('run_id','episode_id','action_id')):
            raise ValueError('IDENTITY_MISMATCH')
        if kind=='result':
            self.terminal=event
            return kind
        if kind!='sample' or self.terminal is not None:
            raise ValueError('INVALID_EVENT_ORDER')
        stamp=event.get('sim_time_s')
        frame=event.get('frame')
        if (type(frame) is not int or frame<=self.last_frame or isinstance(stamp,bool)
                or not isinstance(stamp,(int,float)) or not math.isfinite(stamp) or stamp<=self.last_sim):
            raise ValueError('NONMONOTONIC_SAMPLE')
        state=event['state']
        for key in ('x_m','y_m','yaw_rad','speed_mps'):
            value=state[key]
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):
                raise ValueError('INVALID_STATE')
        self.latest=event
        self.last_frame=frame
        self.last_sim=stamp
        return kind
