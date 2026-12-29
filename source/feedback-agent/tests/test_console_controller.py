import unittest
from tempfile import TemporaryDirectory
from unittest.mock import patch
from pathlib import Path
from feedback_agent.demo.configuration import preflight
from feedback_agent.demo.navigation_controls import PANEL,SCRIPT
from feedback_agent.demo.window_feed import WindowFeed


class ConsoleControllerTests(unittest.TestCase):
    def test_controller_is_a_real_top_level_draft_field(self):
        self.assertIn('id="nav-controller"',PANEL)
        self.assertIn('value="stanley"',PANEL)
        self.assertIn("controller:$('nav-controller').value",SCRIPT)

    def test_unknown_controller_rejected_before_scene_mutation(self):
        with self.assertRaisesRegex(ValueError,'INVALID_CONTROLLER'):
            preflight(dict(controller='unknown'),current_world='empty',observation=None,vehicle={})

    def test_capture_uses_owned_background_display(self):
        with TemporaryDirectory() as root,patch('feedback_agent.demo.window_feed.subprocess.Popen') as start:
            feed=WindowFeed(Path(root),'launch-test',display=':123')
            self.assertEqual(start.call_args.kwargs['env']['DISPLAY'],':123')
            self.assertEqual(start.call_args.kwargs['env']['QT_QPA_PLATFORM'],'xcb')
