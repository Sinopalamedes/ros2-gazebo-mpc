import json
from pathlib import Path
import tempfile
import unittest
from vehicle_execution.observability.request_trace import RequestTrace


class RequestTraceTests(unittest.TestCase):
    def test_malformed_scalar_metadata_does_not_break_receive(self):
        trace=RequestTrace(clock=lambda:1.)
        trace.record('received',dict(request_id={'bad':'object'},stamp=10**1000,
                                    sent_monotonic_s=float('inf'),expires_monotonic_s='invalid'))
        self.assertEqual(trace.rows[0],dict(event='received',monotonic_s=1.,request_id=None))

    def test_identity_clock_bounded_history_and_save(self):
        clock=iter([1.,2.,3.]);trace=RequestTrace(capacity=2,clock=lambda:next(clock))
        request=dict(request_id='a',stamp=123,sent_monotonic_s=.5,expires_monotonic_s=1.5)
        for event in ('received','compute_start','reply_published'):trace.record(event,request)
        self.assertEqual(trace.dropped,1)
        self.assertEqual([r['monotonic_s'] for r in trace.rows],[2.,3.])
        with tempfile.TemporaryDirectory() as temporary:
            trace.save(temporary)
            rows=[json.loads(s) for s in (Path(temporary)/'mpc-request-trace.jsonl').read_text().splitlines()]
            self.assertEqual(rows[-1]['request_id'],'a')
            self.assertEqual(json.loads((Path(temporary)/'mpc-request-trace-summary.json').read_text())['dropped'],1)
