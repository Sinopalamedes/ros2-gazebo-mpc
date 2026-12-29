"""Fetch one bounded official OSM sample, preserving provenance and attribution."""
import datetime
import hashlib
import json
from pathlib import Path
import urllib.request
import urllib.parse

QUERY = '[out:xml][timeout:25];way["highway"](48.14,11.54,48.145,11.543);(._;>;);out body;'
URL = 'https://overpass.kumi.systems/api/interpreter?' + urllib.parse.urlencode(dict(data=QUERY))


def main():
    target = Path(__file__).with_name('munich.osm')
    if target.exists():
        raise SystemExit('Refusing to overwrite frozen map; use a new revision explicitly.')
    request = urllib.request.Request(URL, headers={'User-Agent': 'feedback-agent-research/0.1'})
    with urllib.request.urlopen(request, timeout=40) as response:
        data = response.read(20_000_001)
    if len(data) > 20_000_000 or b'<osm' not in data[:1000]:
        raise ValueError('INVALID_OR_OVERSIZED_OSM')
    target.write_bytes(data)
    source = dict(url=URL, bbox=[11.54, 48.14, 11.543, 48.145],
                  retrieved_at=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                  sha256=hashlib.sha256(data).hexdigest(), bytes=len(data),
                  attribution='OpenStreetMap contributors', license='ODbL 1.0',
                  license_url='https://www.openstreetmap.org/copyright',
                  scope='real road topology; not HD map, live obstacles or execution permission')
    target.with_suffix('.source.json').write_text(json.dumps(source, indent=2), encoding='utf-8')
    print(json.dumps(source))


if __name__ == '__main__':
    main()
