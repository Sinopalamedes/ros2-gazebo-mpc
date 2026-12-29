from tempfile import TemporaryDirectory
import unittest
from feedback_agent.demo.runtime import Runtime
from feedback_agent.demo.workspace_console import Console


class ConsoleRecordsTests(unittest.TestCase):
    def test_records_page_exposes_owned_locations_and_read_only_entries(self):
        with TemporaryDirectory() as root:
            r=Runtime(root,headless=True);c=Console(r)
            try:
                page=c.records_page()
                self.assertIn('navigation',page)
                self.assertIn('configurations',page)
                self.assertIn('tasks',page)
                self.assertIn('/details/navigation',page)
                self.assertIn('/details/task',page)
                self.assertNotIn('<script',page)
            finally:c.close();r.close()

    def test_details_kind_is_allowlisted(self):
        with TemporaryDirectory() as root:
            r=Runtime(root,headless=True);c=Console(r)
            try:
                with self.assertRaises(ValueError):c.details_page('../../secret')
                self.assertIn('尚无',c.details_page('navigation'))
            finally:c.close();r.close()
