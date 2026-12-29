from tempfile import TemporaryDirectory
from types import SimpleNamespace
from pathlib import Path
import os
from unittest.mock import patch
import unittest
from feedback_agent.demo.runtime import Runtime
from feedback_agent.demo.window_feed import WindowFeed


class FramePerformanceTests(unittest.TestCase):
    @unittest.skipUnless(os.name=='posix' and Path('/dev/shm').is_dir(),'Linux shared memory required')
    def test_live_frames_use_memory_and_archive_on_close(self):
        with TemporaryDirectory() as root,patch('feedback_agent.demo.window_feed.subprocess.Popen') as spawn:
            spawn.return_value.poll.return_value=0
            spawn.return_value.pid=1234
            feed=WindowFeed(root,'launch-test')
            try:
                self.assertEqual(feed.live_output.parent,Path('/dev/shm'))
                (feed.live_output/'gazebo.jpg').write_bytes(b'latest-frame')
                (feed.live_output/'status.json').write_text('{}')
                self.assertEqual(feed.last_frame('gazebo')[0],b'latest-frame')
                live=feed.live_output
            finally:feed.close()
            self.assertEqual((feed.output/'gazebo.jpg').read_bytes(),b'latest-frame')
            self.assertFalse(live.exists())

    def test_requested_frame_does_not_read_hidden_window(self):
        with TemporaryDirectory() as root:
            runtime=Runtime(root,headless=True);reads=[]
            def frame(key):reads.append(key);return key.encode(),123.
            runtime.feed=SimpleNamespace(last_frame=frame,placeholder=b'',close=lambda:None)
            try:
                self.assertEqual(runtime.image('gazebo'),b'gazebo')
                self.assertEqual(reads,['gazebo'])
                self.assertEqual(runtime.cached_stamps['gazebo'],123.)
            finally:runtime.close()
