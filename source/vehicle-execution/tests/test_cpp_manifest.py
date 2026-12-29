import importlib.util
import json
import os
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]


@unittest.skipUnless(os.name=='posix' and (ROOT/'cpp/build/build-manifest.json').exists(), 'Requires native build identity')
class NativeIdentityTests(unittest.TestCase):
    def test_runtime_snapshot_binds_binary_and_rejects_modified_source_or_binary(self):
        spec=importlib.util.spec_from_file_location('cpp_identity',ROOT/'scripts/cpp_manifest.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        identity=json.loads((ROOT/'cpp/build/build-manifest.json').read_text())
        with tempfile.TemporaryDirectory() as directory:
            tmp=Path(directory)
            for relative in identity['sources']:
                dest=tmp/relative;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/relative,dest)
            build=tmp/'cpp/build';build.mkdir()
            for name in ['build-manifest.json']+list(identity.get('artifacts',{'vehicle_actuator_guard':None})):
                shutil.copy2(ROOT/'cpp/build'/name,build/name)
            runtime=tmp/'runtime';runtime.mkdir();module.root=tmp
            with patch('sys.argv',['cpp_manifest.py','--snapshot',str(runtime)]):module.main()
            self.assertEqual((runtime/'vehicle-actuator-guard').read_bytes(),(build/'vehicle_actuator_guard').read_bytes())
            self.assertEqual(json.loads((runtime/'actuator-implementation.json').read_text()),identity)
            if 'vehicle_mpc_node' in identity.get('artifacts',{}):
                with patch('sys.argv',['cpp_manifest.py','--snapshot-node',str(runtime)]):module.main()
                self.assertEqual((runtime/'vehicle-mpc-node').read_bytes(),(build/'vehicle_mpc_node').read_bytes())
                self.assertEqual((runtime/'libvehicle_baseline_core.so').read_bytes(),(build/'libvehicle_baseline_core.so').read_bytes())
                saved=json.loads((runtime/'mpc-node-implementation.json').read_text())
                self.assertEqual(saved['runtime_artifacts']['vehicle-mpc-node'],identity['artifacts']['vehicle_mpc_node'])
            if 'dds_profile_probe' in identity.get('artifacts',{}):
                shutil.copy2(ROOT/'configs/mpc-loopback-udp.xml',runtime/'mpc-transport.xml')
                with patch('sys.argv',['cpp_manifest.py','--validate-profile',str(runtime/'mpc-transport.xml')]):module.main()
                self.assertTrue(json.loads((runtime/'mpc-transport-validation.json').read_text())['validation']['passed'])
                bad=tmp/'invalid-profile';bad.mkdir()
                shutil.copy2(ROOT/'cpp/tests/invalid-dds.xml',bad/'mpc-transport.xml')
                with patch('sys.argv',['cpp_manifest.py','--validate-profile',str(bad/'mpc-transport.xml')]), \
                     self.assertRaisesRegex(RuntimeError,'DDS_PROFILE_VALIDATION_FAILED'):module.main()
                self.assertFalse((bad/'mpc-transport-validation.json').exists())
            source=tmp/next(iter(identity['sources']));original=source.read_bytes()
            source.write_bytes(original+b'\n// changed after build\n')
            with patch('sys.argv',['cpp_manifest.py']),self.assertRaisesRegex(RuntimeError,'CPP_BUILD_STALE'):module.main()
            source.write_bytes(original)
            with (build/'vehicle_actuator_guard').open('ab') as stream:stream.write(b'changed')
            with patch('sys.argv',['cpp_manifest.py']),self.assertRaisesRegex(RuntimeError,'CPP_BUILD_STALE'):module.main()
