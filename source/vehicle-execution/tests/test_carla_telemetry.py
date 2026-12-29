import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import queue

from vehicle_execution.observability.carla_telemetry import TelemetryWriter, JsonTail, TelemetryState


def header(run='run1'):
    return dict(kind='reference', run_id=run, episode_id='episode', action_id='action',
                frame_id='world', points=[[0.,0.],[5.,0.]])


def sample(frame=1, stamp=.1):
    return dict(kind='sample',run_id='run1',episode_id='episode',action_id='action',
                frame=frame,sim_time_s=stamp,state=dict(x_m=0.,y_m=0.,yaw_rad=0.,speed_mps=.1),
                control=dict(acceleration_mps2=.2,steer_rad=0.),diagnostics=dict(cross_track_error_m=.01))


class CarlaTelemetryTests(unittest.TestCase):
    def test_terminal_survives_sample_queue_saturation(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'stream'
            writer=TelemetryWriter(path)
            writer(header())
            terminal=dict(kind='result',run_id='run1',episode_id='episode',action_id='action',status='passed')
            with patch.object(writer.queue,'put_nowait',side_effect=queue.Full):
                self.assertFalse(writer(sample()))
                self.assertTrue(writer(terminal))
            self.assertTrue(writer.close())
            self.assertEqual(JsonTail(path).poll(),[header(),terminal])
            self.assertEqual(writer.dropped,1)

    def test_writer_and_partial_tail_preserve_packets(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'stream.ndjson'
            writer=TelemetryWriter(path)
            self.assertTrue(writer(header()))
            self.assertTrue(writer(sample()))
            self.assertTrue(writer.close())
            self.assertEqual(JsonTail(path).poll(),[header(),sample()])
            with self.assertRaises(FileExistsError):
                TelemetryWriter(path)
            with path.open('ab') as handle:
                handle.write(b'{"kind":')
            tail=JsonTail(path)
            self.assertEqual(len(tail.poll()),2)
            with path.open('ab') as handle:
                handle.write(b'"result"}\n')
            self.assertEqual(tail.poll(),[dict(kind='result')])

    def test_identity_time_and_nonfinite_data_rejected(self):
        state=TelemetryState()
        with self.assertRaises(ValueError):state.accept(sample())
        state.accept(header())
        state.accept(sample())
        for event in (sample(),sample(2,.1),dict(sample(2,.2),run_id='wrong'),
                      dict(sample(2,.2),state=dict(x_m=float('nan'),y_m=0.,yaw_rad=0.,speed_mps=0.))):
            with self.subTest(event=event),self.assertRaises(ValueError):state.accept(event)
        self.assertEqual(state.last_frame,1)
        state.accept(header('new-run'))
        self.assertEqual(state.last_frame,-1)

    def test_bad_json_line_does_not_hide_following_valid_packet(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'stream'
            path.write_text('bad\n'+json.dumps(header())+'\n')
            reader=JsonTail(path)
            self.assertEqual(reader.poll(),[header()])
            self.assertEqual(reader.rejected,1)

    def test_oversized_line_does_not_block_following_packet(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'stream'
            path.write_bytes(b'x'*(2*1024*1024+10)+b'\n'+json.dumps(header()).encode()+b'\n')
            reader=JsonTail(path)
            packets=[]
            for _ in range(4):packets.extend(reader.poll())
            self.assertEqual(packets,[header()])
            self.assertEqual(reader.rejected,1)


if __name__=='__main__':unittest.main()
