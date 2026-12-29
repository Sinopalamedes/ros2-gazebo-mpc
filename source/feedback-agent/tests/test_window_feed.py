import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import unittest
from unittest.mock import patch

from feedback_agent.demo.window_feed import WindowFeed


class WindowFeedTests(unittest.TestCase):
    def test_missing_failed_and_stale_images_never_reuse_pixels(self):
        with TemporaryDirectory() as directory:
            feed = WindowFeed(directory, 'launch-owned', start=False)
            self.assertEqual(feed.image('gazebo'), feed.placeholder)
            p = feed.output / 'gazebo.jpg'; p.write_bytes(b'owned-frame')
            status = feed.output / 'status.json'
            status.write_text(json.dumps(dict(gazebo=dict(available=True))))
            self.assertEqual(feed.image('gazebo'), b'owned-frame')
            status.write_text(json.dumps(dict(gazebo=dict(available=False))))
            self.assertEqual(feed.image('gazebo'), feed.placeholder)
            status.write_text(json.dumps(dict(gazebo=dict(available=True))))
            os.utime(p, (1, 1))
            self.assertEqual(feed.image('gazebo'), feed.placeholder)
            feed.close()
            self.assertFalse(json.loads((feed.output / 'cleanup.json').read_text())['alive'])

    def test_blocked_frame_read_does_not_block_task_events(self):
        from feedback_agent.demo.live_console import Console
        started, release, published = threading.Event(), threading.Event(), threading.Event()
        class Feed:
            def __init__(self, *args): pass
            def image(self, key): started.set(); release.wait(3); return b'frame'
            def close(self): pass
        with TemporaryDirectory() as directory, patch('feedback_agent.demo.live_console.WindowFeed', Feed):
            console = Console(directory, dict(run_id='owned', episode_id='episode'), 'http://127.0.0.1:1', 'launch-owned')
            reader = threading.Thread(target=lambda: console.window_image('gazebo'))
            publisher = threading.Thread(target=lambda: (console.publish(dict(event='phase', phase='RUNNING')), published.set()))
            try:
                reader.start(); self.assertTrue(started.wait(1))
                publisher.start(); self.assertTrue(published.wait(.5))
                self.assertEqual(console.state['phase'], 'RUNNING')
            finally:
                release.set(); reader.join(2); publisher.join(2); console.close()


if __name__ == '__main__': unittest.main()
