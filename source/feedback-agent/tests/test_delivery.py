import hashlib
import json
from pathlib import Path
import tempfile
import unittest
import zipfile

from tools.package_demo import build_bundle
from feedback_agent.demo.backend import p1_available


@unittest.skipUnless(p1_available(), "P1 source snapshot required for standalone bundle")
class SourceDeliveryTests(unittest.TestCase):
    def test_source_bundle_manifest_and_required_entrypoints(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)/"delivery.zip"
            result = build_bundle(target)
            self.assertGreater(result["bytes"], 0)
            with zipfile.ZipFile(target) as archive:
                names = archive.namelist()
                self.assertTrue(any(n.endswith("/demo/static/index.html") for n in names))
                self.assertTrue(any(n.endswith("/execution/engine.py") for n in names))
                self.assertTrue(any(n.endswith("/start-demo.cmd") for n in names))
                self.assertTrue(any(n.endswith("/tests/test_demo.py") for n in names))
                self.assertTrue(any(n.endswith("/state/monitor.py") for n in names))
                self.assertTrue(any(n.endswith("/BASELINE.md") for n in names))
                self.assertTrue(any(n.endswith("/examples/planning/curve.json") for n in names))
                self.assertFalse(any("/runs/" in n or "/reports/" in n or "/ros/" in n or ".env" in n for n in names))
                manifest = json.loads(archive.read("feedback-agent-mvp/BUILD_MANIFEST.json"))
                for name, digest in manifest["files"].items():
                    self.assertEqual(hashlib.sha256(archive.read(name)).hexdigest(), digest, name)
            with self.assertRaisesRegex(ValueError, "OUTPUT_EXISTS"):
                build_bundle(target)
