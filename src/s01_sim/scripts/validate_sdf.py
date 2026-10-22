#!/usr/bin/env python3
"""Structural conversion gate; actual Gazebo loading remains a runtime check."""
from collections import Counter
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def validate(xml_text):
    try:
        root = ET.fromstring(xml_text)
    except ET.ParseError as exc:
        raise ValueError(f'Malformed SDF: {exc}') from exc
    if root.tag != 'sdf' or not root.findall('.//model'):
        raise ValueError('SDF must contain a model')
    for model in root.iter('model'):
        names = [child.get('name') for child in model
                 if child.tag in ('link', 'joint', 'frame', 'model')]
        duplicates = [name for name, count in Counter(names).items() if count > 1]
        if None in names or duplicates:
            raise ValueError(f"Invalid frame names in {model.get('name')}: {duplicates}")


if __name__ == '__main__':
    try:
        validate(Path(sys.argv[1]).read_text())
    except (ValueError, OSError) as exc:
        sys.exit(str(exc))
