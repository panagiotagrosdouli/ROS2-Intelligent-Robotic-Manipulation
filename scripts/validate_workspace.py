#!/usr/bin/env python3
"""Lightweight syntax checks; this does not replace colcon, xacro or ROS runtime tests."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import yaml

root = Path(__file__).resolve().parents[1]
errors = []
for path in sorted(root.glob('ros2_ws/src/**/package.xml')):
    try:
        ET.parse(path)
    except ET.ParseError as exc:
        errors.append(f'{path}: {exc}')
for pattern in ('*.yaml', '*.yml'):
    for path in sorted(root.glob(f'ros2_ws/src/**/{pattern}')):
        try:
            with path.open(encoding='utf-8') as stream:
                yaml.safe_load(stream)
        except yaml.YAMLError as exc:
            errors.append(f'{path}: {exc}')
for path in sorted(root.glob('ros2_ws/src/**/*.xacro')) + sorted(root.glob('ros2_ws/src/**/*.srdf')) + sorted(root.glob('ros2_ws/src/**/*.sdf')):
    try:
        ET.parse(path)
    except ET.ParseError as exc:
        errors.append(f'{path}: {exc}')
if errors:
    print('\n'.join(errors), file=sys.stderr)
    sys.exit(1)
print('Static XML/YAML syntax checks passed. ROS runtime behavior was not checked.')
