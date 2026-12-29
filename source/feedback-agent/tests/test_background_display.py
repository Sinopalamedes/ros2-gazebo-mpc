import os
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
import unittest
from feedback_agent.demo.background_display import background_display


@unittest.skipUnless(os.name=='posix' and shutil.which('Xvfb') and shutil.which('xcompmgr'),'Linux virtual display dependencies required')
class BackgroundDisplayTests(unittest.TestCase):
    def test_owned_display_is_private_and_environment_restored(self):
        previous=dict(os.environ)
        with TemporaryDirectory() as root:
            with background_display(Path(root)/'display') as display:
                self.assertNotEqual(display,previous.get('DISPLAY'))
                self.assertEqual(os.environ['DISPLAY'],display)
                self.assertEqual(os.environ['QT_QPA_PLATFORM'],'xcb')
                self.assertNotIn('WAYLAND_DISPLAY',os.environ)
                self.assertTrue(Path('/tmp/.X'+display[1:]+'-lock').exists())
            self.assertEqual(dict(os.environ),previous)
            self.assertFalse(Path('/tmp/.X'+display[1:]+'-lock').exists())
