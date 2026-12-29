"""Check native launch ownership without starting a simulator."""
import json,os,subprocess,sys,tempfile
from pathlib import Path
import unittest
ROOT=Path(__file__).resolve().parents[1]


@unittest.skipUnless(os.name=='posix','Requires Bash runtime')
class CppLauncherTests(unittest.TestCase):
    def test_native_entry_rejects_backend_override_and_missing_settings(self):
        for args in (['--guard','python'],['--controller-config']):
            result=subprocess.run(['/bin/bash',str(ROOT/'scripts/run_cpp_baseline.sh'),*args],capture_output=True,text=True)
            self.assertEqual(result.returncode,2)

    def test_native_entry_pins_backends_and_cleans_transport_overrides(self):
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory);capture=folder/'capture.json';fake=folder/'bash'
            fake.write_text('#!'+sys.executable+'\nimport os,sys,json\nfrom pathlib import Path\n'
                'Path(os.environ["CAPTURE_NATIVE_ARGS"]).write_text(json.dumps(dict(args=sys.argv[1:],'
                'old_config=os.environ.get("VEHICLE_CONTROLLER_CONFIG"),old_xml=os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"))))\n')
            fake.chmod(0o755)
            env=dict(os.environ,PATH=str(folder)+os.pathsep+os.environ['PATH'],CAPTURE_NATIVE_ARGS=str(capture),
                VEHICLE_CONTROLLER_CONFIG='old',FASTRTPS_DEFAULT_PROFILES_FILE='old')
            subprocess.run(['/bin/bash',str(ROOT/'scripts/run_cpp_baseline.sh'),'--target','C'],env=env,check=True)
            result=json.loads(capture.read_text());args=result['args']
            for option in ('--mpc-node','--mpc-core','--guard'):self.assertEqual(args[args.index(option)+1],'cpp')
            self.assertIn('max_speed:=1.0',args);self.assertIsNone(result['old_config']);self.assertIsNone(result['old_xml'])
