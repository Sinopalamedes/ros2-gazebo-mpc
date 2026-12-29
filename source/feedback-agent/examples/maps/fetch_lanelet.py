"""Refresh the official example into a new directory; never replace frozen samples."""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import urllib.request
import xml.etree.ElementTree as ET


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    if any((args.output/n).exists() for n in ('karlsruhe.osm','karlsruhe.source.json','LANELET2-LICENSE.txt')):
        raise ValueError('OUTPUT_EXISTS_USE_NEW_REVISION_DIRECTORY')
    base='https://raw.githubusercontent.com/fzi-forschungszentrum-informatik/Lanelet2/master/'
    url=base+'lanelet2_maps/res/mapping_example.osm'
    with urllib.request.urlopen(url,timeout=30) as response:data=response.read(2_000_001)
    if len(data)>2_000_000 or b'<!ENTITY' in data or b'<!DOCTYPE' in data:raise ValueError('INVALID_MAP')
    root=ET.fromstring(data)
    if root.tag!='osm' or not root.findall('relation'):raise ValueError('INVALID_MAP')
    with urllib.request.urlopen(base+'LICENSE',timeout=20) as response:license_data=response.read(100001)
    if len(license_data)>100000:raise ValueError('INVALID_LICENSE')
    source=dict(url=url,retrieved_at=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        sha256=hashlib.sha256(data).hexdigest(),bytes=len(data),
        attribution='FZI Research Center for Information Technology / Lanelet2 contributors',
        license_url='https://github.com/fzi-forschungszentrum-informatik/Lanelet2/blob/master/LICENSE',
        scope='official mapping example at Karlsruhe coordinates; no accuracy or complete driving-semantics guarantee')
    (args.output/'karlsruhe.osm').write_bytes(data)
    (args.output/'LANELET2-LICENSE.txt').write_bytes(license_data)
    (args.output/'karlsruhe.source.json').write_text(json.dumps(source,indent=2),encoding='utf-8')
    print(json.dumps(source))


if __name__=='__main__':main()
