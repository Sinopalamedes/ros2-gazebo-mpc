import importlib.util
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from analyze_request_trace import analyze


class PublicationTraceTests(unittest.TestCase):
    def test_analysis_prefers_direct_publish_boundary_and_supports_old_trace(self):
        record=dict(diagnostic=dict(mpc_request_id='r',client_started_monotonic_s=1.,
                    control_budget_s=.08,controller_error='MPC_TIMEOUT'))
        rows=[dict(event='received',request_id='r',monotonic_s=1.01,callback_entered_monotonic_s=1.01),
              dict(event='controller_start',request_id='r',monotonic_s=1.02),
              dict(event='reply_published',request_id='r',monotonic_s=1.1,publish_finished_monotonic_s=1.05)]
        with tempfile.TemporaryDirectory() as temporary:
            directory=Path(temporary)
            (directory/'mpc-request-trace-summary.json').write_text(json.dumps(dict(dropped=0)))
            def check(expected):
                (directory/'mpc-request-trace.jsonl').write_text('\n'.join(json.dumps(r) for r in rows))
                self.assertEqual(analyze([record],directory)['results'][0]['classification'],expected)
            check('return_path_or_client_dispatch')
            del rows[-1]['publish_finished_monotonic_s']
            check('server_reply_after_deadline')

    @unittest.skipUnless(importlib.util.find_spec('rclpy'), 'Requires ROS')
    def test_reply_records_wall_cpu_and_direct_end_without_changing_payload(self):
        from vehicle_execution.ros.mpc_node import MpcNode
        from vehicle_execution.observability.request_trace import RequestTrace
        sent=[]
        node=SimpleNamespace(publisher=SimpleNamespace(publish=sent.append),
                             request_trace=RequestTrace(clock=lambda:16.))
        with patch('vehicle_execution.ros.mpc_node.time.monotonic',side_effect=[10.,11.,15.]), \
             patch('vehicle_execution.ros.mpc_node.time.thread_time',side_effect=[1.,2.]), \
             patch('vehicle_execution.ros.mpc_node.time.process_time',side_effect=[3.,5.]):
            MpcNode.reply(node,dict(request_id='r',stamp=1),dict(error='expected'))
        self.assertEqual(json.loads(sent[0].data),dict(error='expected',request_id='r',stamp=1))
        row=node.request_trace.rows[-1]
        self.assertEqual((row['encode_wall_s'],row['publish_wall_s']),(1.,4.))
        self.assertEqual((row['publish_thread_cpu_s'],row['publish_process_cpu_s']),(1.,2.))
        self.assertEqual(row['publish_finished_monotonic_s'],15.)
