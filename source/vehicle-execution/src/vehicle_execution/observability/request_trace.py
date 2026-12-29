"""Bounded in-memory request timeline; file I/O only during orderly shutdown."""
from collections import deque
import json
import math
from pathlib import Path
import time


class RequestTrace:
    def __init__(self, capacity=8192, clock=time.monotonic):
        self.rows=deque(maxlen=capacity)
        self.dropped=0
        self.clock=clock

    def record(self,event,request,**details):
        row=dict(event=event,monotonic_s=self.clock(),request_id=request.get('request_id'))
        if not isinstance(row['request_id'],str):row['request_id']=None
        else:row['request_id']=row['request_id'][:128]
        for key in ('stamp','sent_monotonic_s','expires_monotonic_s'):
            value=request.get(key)
            if type(value) is int and abs(value)<2**63:
                row[key]=value
            elif type(value) is float and math.isfinite(value):
                row[key]=value
        row.update(details)
        if len(self.rows)==self.rows.maxlen:self.dropped+=1
        self.rows.append(row)

    def save(self,directory):
        directory=Path(directory)
        (directory/'mpc-request-trace.jsonl').write_text(''.join(json.dumps(row,allow_nan=False)+'\n' for row in self.rows),encoding='utf-8')
        (directory/'mpc-request-trace-summary.json').write_text(json.dumps(dict(samples=len(self.rows),dropped=self.dropped,capacity=self.rows.maxlen)),encoding='utf-8')
