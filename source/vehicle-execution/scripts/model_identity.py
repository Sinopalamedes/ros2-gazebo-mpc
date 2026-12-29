"""Keep exact artifact identity separate from parsed URDF structure identity."""
import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET


def description_identity(filename):
    content=Path(filename).read_bytes()
    parsed=ET.fromstring(content)  # Drops XML comments, including xacro's per-instance source-path banner.
    return dict(raw_sha256=hashlib.sha256(content).hexdigest(),
                structure_sha256=hashlib.sha256(ET.tostring(parsed,encoding='utf-8')).hexdigest())
