from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from process_sample import sample_main_thread,find_mpc_child


class ProcessSampleTests(unittest.TestCase):
    def test_comm_spaces_scheduler_and_owned_direct_child(self):
        with tempfile.TemporaryDirectory() as temporary:
            proc=Path(temporary);child=proc/'12';child.mkdir()
            fields=['S']+['0']*20;fields[11]='5';fields[12]='7'
            (child/'stat').write_text('12 (name with ) spaces) '+' '.join(fields))
            (child/'schedstat').write_text('100 200 3')
            (child/'wchan').write_text('futex_wait_queue')
            (child/'cmdline').write_bytes(b'python\0-m\0vehicle_execution.ros.mpc_node\0')
            parent=proc/'10/task/10';parent.mkdir(parents=True);(parent/'children').write_text('12')
            self.assertEqual(find_mpc_child(10,proc),12)
            result=sample_main_thread(12,proc)
            self.assertEqual((result['state'],result['user_ticks'],result['system_ticks']),('S',5,7))
            self.assertEqual((result['cpu_runtime_ns'],result['run_queue_wait_ns'],result['timeslices']),(100,200,3))
            self.assertEqual(result['wait_channel'],'futex_wait_queue')

    def test_disappearing_process_is_optional_diagnostic(self):
        with tempfile.TemporaryDirectory() as temporary:
            proc=Path(temporary)
            self.assertIsNone(find_mpc_child(10,proc))
            self.assertEqual(sample_main_thread(12,proc)['sample_error'],'FileNotFoundError')
