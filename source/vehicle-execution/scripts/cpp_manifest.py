"""Build identity and immutable runtime snapshots; reject stale native binaries."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import zipfile

root=Path(__file__).resolve().parents[1]


def source_hashes():
    return {f.relative_to(root).as_posix():hashlib.sha256(f.read_bytes()).hexdigest()
            for f in sorted((root/'cpp').rglob('*')) if f.is_file() and 'build' not in f.relative_to(root/'cpp').parts}


def main():
    p=argparse.ArgumentParser();p.add_argument('--write',action='store_true');p.add_argument('--snapshot');p.add_argument('--snapshot-core');p.add_argument('--snapshot-node');p.add_argument('--validate-profile');p.add_argument('--python',action='store_true');a=p.parse_args()
    binary=root/'cpp/build/vehicle_actuator_guard';manifest=root/'cpp/build/build-manifest.json'
    if a.python:
        result=dict(backend='python')
    elif a.write:
        result=dict(backend='cpp',sources=source_hashes(),binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
            compiler=subprocess.run(['c++','--version'],check=True,capture_output=True,text=True).stdout.splitlines()[0])
        result['artifacts']={name:hashlib.sha256((root/'cpp/build'/name).read_bytes()).hexdigest()
                             for name in ['vehicle_actuator_guard','libvehicle_baseline_core.so','vehicle_mpc_node','dds_profile_probe']
                             if (root/'cpp/build'/name).is_file()}
        manifest.write_text(json.dumps(result,indent=2));return
    else:
        result=json.loads(manifest.read_text())
        if result['sources']!=source_hashes() or result['binary_sha256']!=hashlib.sha256(binary.read_bytes()).hexdigest():
            raise RuntimeError('CPP_BUILD_STALE: run bash scripts/build_cpp.sh')
        for name,digest in result.get('artifacts',{}).items():
            if hashlib.sha256((root/'cpp/build'/name).read_bytes()).hexdigest()!=digest:
                raise RuntimeError('CPP_BUILD_STALE: native artifact modified')
    if a.validate_profile:
        profile=Path(a.validate_profile);out=profile.parent
        if 'dds_profile_probe' not in result.get('artifacts',{}):raise RuntimeError('DDS_PROFILE_PROBE_NOT_BUILT')
        shutil.copy2(root/'cpp/build/dds_profile_probe',out/'dds-profile-probe')
        checked=subprocess.run([str(out/'dds-profile-probe'),str(profile)],capture_output=True,text=True)
        (out/'mpc-transport-validation.log').write_text(checked.stdout+checked.stderr)
        if checked.returncode:raise RuntimeError('DDS_PROFILE_VALIDATION_FAILED: see mpc-transport-validation.log')
        validation=json.loads([line for line in checked.stdout.splitlines() if line.startswith('{')][-1])
        if not validation.get('passed'):raise RuntimeError('DDS_PROFILE_VALIDATION_FAILED')
        saved=dict(validation=validation,profile_sha256=hashlib.sha256(profile.read_bytes()).hexdigest(),
                   probe_sha256=result['artifacts']['dds_profile_probe'],native_identity=result)
        (out/'mpc-transport-validation.json').write_text(json.dumps(saved,indent=2))
        with zipfile.ZipFile(out/'mpc-transport-source.zip','x',zipfile.ZIP_DEFLATED) as z:
            for relative in result['sources']:z.write(root/relative,relative)
    if a.snapshot_core:
        out=Path(a.snapshot_core)
        library='libvehicle_baseline_core.so'
        if library not in result.get('artifacts',{}):
            raise RuntimeError('CPP_BASELINE_NOT_BUILT')
        shutil.copy2(root/'cpp/build'/library,out/library)
        with zipfile.ZipFile(out/'mpc-core-source.zip','x',zipfile.ZIP_DEFLATED) as z:
            for relative in result['sources']:z.write(root/relative,relative)
        core=dict(result,artifact=library,binary_sha256=result['artifacts'][library])
        (out/'mpc-core-implementation.json').write_text(json.dumps(core,indent=2))
    if a.snapshot_node:
        out=Path(a.snapshot_node)
        required=['vehicle_mpc_node','libvehicle_baseline_core.so']
        if any(name not in result.get('artifacts',{}) for name in required):
            raise RuntimeError('CPP_MPC_NODE_NOT_BUILT')
        shutil.copy2(root/'cpp/build/vehicle_mpc_node',out/'vehicle-mpc-node')
        shutil.copy2(root/'cpp/build/libvehicle_baseline_core.so',out/'libvehicle_baseline_core.so')
        with zipfile.ZipFile(out/'mpc-node-source.zip','x',zipfile.ZIP_DEFLATED) as z:
            for relative in result['sources']:z.write(root/relative,relative)
        node=dict(result,artifact='vehicle_mpc_node',binary_sha256=result['artifacts']['vehicle_mpc_node'],
                  runtime_artifacts={'vehicle-mpc-node':result['artifacts']['vehicle_mpc_node'],
                                     'libvehicle_baseline_core.so':result['artifacts']['libvehicle_baseline_core.so']})
        (out/'mpc-node-implementation.json').write_text(json.dumps(node,indent=2))
    if a.snapshot:
        out=Path(a.snapshot)
        if result['backend']=='cpp':
            shutil.copy2(binary,out/'vehicle-actuator-guard')
            with zipfile.ZipFile(out/'guard-source.zip','x',zipfile.ZIP_DEFLATED) as z:
                for relative in result['sources']:z.write(root/relative,relative)
        (out/'actuator-implementation.json').write_text(json.dumps(result,indent=2))


if __name__=='__main__':main()
