import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from feedback_agent.demo.runtime import Runtime


class WorkspaceRestoreTests(unittest.TestCase):
    def test_restart_restores_recorded_world_without_connecting_or_motion(self):
        with TemporaryDirectory() as root:
            (Path(root)/'provider.json').write_text(json.dumps(dict(world='route-obstacle',identity=dict(run_id='recorded',episode_id='recorded'))),encoding='utf-8')
            r=Runtime(root,headless=True)
            try:
                self.assertEqual(r.world,'route-obstacle')
                self.assertFalse(r.connected)
                self.assertIsNone(r.navigation)
                self.assertFalse(r.navigation_readiness()['ready'])
            finally:r.close()
