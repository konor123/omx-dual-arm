"""Read configs/floor.yaml (optional): how far each follower stays off the floor.

    margin: 3          # mm the lowest point of a follower stays above the floor
    sets:
      left:
        floor: 0       # mm, floor height from the bottom of that follower's base

Lengths are millimetres. A missing file, or a set the file leaves out, takes
the defaults: margin 3 mm, floor 0 (the base stands on the floor).

    python3 -m omx_floor_guard.config --floor-file configs/floor.yaml --sets left,right

checks the file and prints the limit of each set.
"""
import argparse
import math
import os
import sys

import yaml

MM = 0.001
DEFAULT_MARGIN = 3.0
DEFAULT_FLOOR = 0.0
MAX_MARGIN = 50.0
MAX_FLOOR = 200.0


def _number(where, value, low, high):
    if isinstance(value, bool):
        raise ValueError(f'{where} must be a number in mm.')
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError(f'{where} must be a number in mm.') from None
    if not math.isfinite(number) or not low <= number <= high:
        raise ValueError(f'{where} is {value}. It must be between {low:g} and {high:g} mm.')
    return number


def load(path, names):
    """{set: (floor, margin)} in metres for the sets in names."""
    data = {}
    if path and os.path.isfile(path):
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        if not isinstance(data, dict):
            raise ValueError(f'{path}: expected margin and sets.')
    unknown = [k for k in data if k not in ('margin', 'sets')]
    if unknown:
        raise ValueError(f'{path}: unknown keys {unknown}.')
    margin = _number('margin', data.get('margin', DEFAULT_MARGIN), 0.0, MAX_MARGIN)
    sets = data.get('sets') or {}
    if not isinstance(sets, dict):
        raise ValueError(f'{path}: "sets" must map set names to their floor.')
    out = {}
    for name in names:
        entry = sets.get(name) or {}
        if not isinstance(entry, dict) or [k for k in entry if k != 'floor']:
            raise ValueError(f'{path}: set "{name}" takes only floor.')
        floor = _number(f'sets.{name}.floor', entry.get('floor', DEFAULT_FLOOR), -MAX_FLOOR, MAX_FLOOR)
        out[name] = (floor * MM, margin * MM)
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--floor-file', default='')
    parser.add_argument('--sets', required=True, help='comma separated set names')
    args = parser.parse_args()
    try:
        limits = load(args.floor_file, [n for n in args.sets.split(',') if n])
    except ValueError as error:
        print(error, file=sys.stderr)
        sys.exit(2)
    for name, (floor, margin) in limits.items():
        print(f'{name}: floor {floor / MM:g} mm, margin {margin / MM:g} mm')


if __name__ == '__main__':
    main()
