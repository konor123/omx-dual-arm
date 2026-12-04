#!/usr/bin/env python3
"""Read configs/sets.yaml for the omx script. Runs inside the robot container."""
import argparse
import os
import sys

import yaml

DEFAULT_FILE = os.path.join(
    os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'configs', 'sets.yaml')
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']


def fail(message):
    print(message, file=sys.stderr)
    sys.exit(1)


def load(path):
    if not os.path.isfile(path):
        fail(f'{path} not found. Run: ./omx ports')
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data.get('sets'), dict) or not data['sets']:
        fail(f'{path}: "sets" must list at least one set.')
    return data


def select(data, names):
    unknown = [n for n in names if n not in data['sets']]
    if unknown:
        fail(f'Unknown set: {" ".join(unknown)}. Sets: {" ".join(data["sets"])}')
    return names or list(data['sets'])


def cyclo_config(set_name, cameras):
    robot_type = f'omx_{set_name}'
    images = {
        name: {
            'topic': f'/{name}/image_raw/compressed',
            'msg_type': 'sensor_msgs/msg/CompressedImage',
        }
        for name in (cameras or ['top', 'side'])
    }
    section = {
        'robot_name': f'OMX {set_name}',
        'urdf_path': 'urdf/omx_f.urdf',
        'observation': {
            'images': images,
            'state': {
                'arm': {
                    'topic': f'/{set_name}/joint_states',
                    'msg_type': 'sensor_msgs/msg/JointState',
                    'joint_names': list(JOINTS),
                },
            },
        },
        'action': {
            'arm': {
                'topic': f'/{set_name}/leader/joint_trajectory',
                'msg_type': 'trajectory_msgs/msg/JointTrajectory',
                'joint_names': list(JOINTS),
            },
        },
        'recording': {'extra_topics': ['/tf']},
    }
    return {'orchestrator': {'ros__parameters': {robot_type: section}}}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--file', default=DEFAULT_FILE)
    sub = parser.add_subparsers(dest='command', required=True)
    for name in ('sets', 'ports'):
        sub.add_parser(name).add_argument('names', nargs='*')
    sub.add_parser('cameras')
    sub.add_parser('cyclo-config').add_argument('set')
    args = parser.parse_args()

    data = load(args.file)
    cameras = data.get('cameras') or {}
    if args.command == 'sets':
        print('\n'.join(select(data, args.names)))
    elif args.command == 'ports':
        for name in select(data, args.names):
            entry = data['sets'][name]
            print(name, entry['leader_port'], entry['follower_port'])
    elif args.command == 'cameras':
        for name, entry in cameras.items():
            device = entry.get('device') if isinstance(entry, dict) else entry
            if device:
                print(name, device)
    elif args.command == 'cyclo-config':
        select(data, [args.set])
        yaml.safe_dump(
            cyclo_config(args.set, cameras), sys.stdout,
            sort_keys=False, default_flow_style=False)


if __name__ == '__main__':
    main()
