"""Inspect only tagged test processes; record selected transport flags and SHM mappings."""
import json
import os
import argparse
from pathlib import Path
import time
from cleanup_runtime import owned_processes

parser=argparse.ArgumentParser();parser.add_argument('--output',required=True)
parser.add_argument('--mode',choices=['both','inherit','UDPv4'],default='both');args=parser.parse_args()
root=Path(__file__).resolve().parents[1];out=root/args.output
expected_modes={'inherit','UDPv4'} if args.mode=='both' else {args.mode}
if out.exists():raise SystemExit('Refusing to overwrite transport audit')
results={};deadline=time.monotonic()+180
while time.monotonic()<deadline and set(results)!=expected_modes:
    for runtime in (root/'runs/instances').glob('launch-*'):
        settings=runtime/'mpc-launch-settings.json'
        if not settings.exists():continue
        requested=json.loads(settings.read_text())['requested_transport']
        if requested not in expected_modes:continue
        if requested in results:continue
        roles={}
        for pid in owned_processes(runtime.name,set()):
            try:
                command=Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
                role=('mpc' if b'vehicle_execution.ros.mpc_node' in command else
                      'vehicle' if b'vehicle_execution.ros.vehicle_node' in command else
                      'guard' if b'vehicle_execution.ros.actuator_guard' in command else None)
                if role is None:continue
                # Read only selected values into the report, never dump the environment.
                values={item.split(b'=',1)[0]:item.split(b'=',1)[1] for item in Path(f'/proc/{pid}/environ').read_bytes().split(b'\0') if b'=' in item}
                flag=values.get(b'FASTDDS_BUILTIN_TRANSPORTS',b'').decode()
                discovery=values.get(b'ROS_AUTOMATIC_DISCOVERY_RANGE',b'').decode()
                profile=values.get(b'FASTRTPS_DEFAULT_PROFILES_FILE',b'').decode()
                fields=Path(f'/proc/{pid}/stat').read_text().rpartition(') ')[2].split()
                age=float(Path('/proc/uptime').read_text().split()[0])-int(fields[19])/os.sysconf('SC_CLK_TCK')
                lines=Path(f'/proc/{pid}/maps').read_text().splitlines()
                if age<4 or not any('libfastrtps' in line for line in lines):continue
                mapped={line.split(maxsplit=5)[5] for line in lines if '/dev/shm/' in line}
                dds_mapped={name for name in mapped if '/fastrtps_' in name or '/fastdds_' in name}
                roles[role]=dict(pid=pid,age_s=age,builtin_transports=flag or None,shared_memory_mapping_names=sorted(mapped),
                                 dds_shared_memory_mapping_names=sorted(dds_mapped),discovery_range=discovery,profile=profile or None)
            except (OSError,ValueError):continue
        if set(roles)!=set(('mpc','vehicle','guard')):continue
        passed=all(roles[r]['discovery_range']=='LOCALHOST' and roles[r]['profile'] is None for r in ('vehicle','guard'))
        if requested=='UDPv4':
            passed &= (roles['mpc']['discovery_range']=='SYSTEM_DEFAULT' and roles['mpc']['profile']==str(runtime/'mpc-transport.xml')
                       and not roles['mpc']['dds_shared_memory_mapping_names'])
        else:passed &= roles['mpc']['discovery_range']=='LOCALHOST' and roles['mpc']['profile'] is None
        results[requested]=dict(runtime_dir=str(runtime),roles=roles,passed=bool(passed))
        print(json.dumps(dict(mode=requested,passed=bool(passed),runtime_dir=str(runtime))),flush=True)
    time.sleep(.1)
report=dict(completed=set(results)==expected_modes,passed=set(results)==expected_modes and all(r['passed'] for r in results.values()),results=results,
            limitation='Age >=4s and libfastrtps mapped; selected flags and DDS-specific mappings support configuration checks, not packet-level delivery tracing. Initial startup observation is separately preserved.')
out.write_text(json.dumps(report,indent=2));print(json.dumps(report))
raise SystemExit(0 if report['passed'] else 1)
