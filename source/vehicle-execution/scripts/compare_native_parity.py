"""Read fixed frozen-oracle inputs; compare controls and all algorithm diagnostics."""
import hashlib,json,math,argparse
from pathlib import Path
from vehicle_execution.control import State,Config
from vehicle_execution.control.native import NativeBaseline
root=Path(__file__).resolve().parents[1];out=root/'reports/native-parity-20261026'
parser=argparse.ArgumentParser();parser.add_argument('--output',default='numeric-parity.json');options=parser.parse_args()
if Path(options.output).name!=options.output:parser.error('output must be a filename')
if (out/options.output).exists():raise SystemExit('refuse overwrite')
freeze=json.loads((out/'freeze.json').read_text())
for name,digest in freeze['protected'].items():assert hashlib.sha256((root/name).read_bytes()).hexdigest()==digest,name
rows=[json.loads(x) for x in (out/'oracle.jsonl').read_text().splitlines()];failures=[];max_control=0.;max_scalar=0.
def compare(expected,actual,where):
    global max_scalar
    if isinstance(expected,bool) or expected is None or isinstance(expected,str):
        if expected!=actual:raise AssertionError((where,expected,actual))
    elif isinstance(expected,(float,int)):
        delta=abs(expected-actual);max_scalar=max(max_scalar,delta)
        if not math.isfinite(actual) or delta>1e-9*max(1.,abs(expected)):raise AssertionError((where,expected,actual))
    elif isinstance(expected,list):
        if len(expected)!=len(actual):raise AssertionError((where,'length'))
        for i,(a,b) in enumerate(zip(expected,actual)):compare(a,b,where+'/'+str(i))
    else:
        for k,v in expected.items():
            if k!='solve_duration_s':compare(v,actual[k],where+'/'+k)
for i,row in enumerate(rows):
    try:
        native=NativeBaseline(root/'cpp/build/libvehicle_baseline_core.so',row['settings'])
        actual=native(State(**row['state']),row['path'],row['previous'],Config(**row['config']),**row['options'])
        expected=row['expected'];delta=max(abs(actual[j]-expected[j]) for j in (0,1));max_control=max(max_control,delta)
        if delta>1e-12:raise AssertionError(('control',expected[:2],actual[:2]))
        compare(expected[2],actual[2],'diagnostic')
    except Exception as error:failures.append(dict(index=i,profile=row['profile'],error=str(error)))
result=dict(passed=not failures,samples=len(rows),max_control_delta=max_control,max_diagnostic_abs_delta=max_scalar,
    failures=failures,frozen_python_unchanged=True)
(out/options.output).write_text(json.dumps(result,indent=2));print(json.dumps(result))
raise SystemExit(0 if result['passed'] else 1)
