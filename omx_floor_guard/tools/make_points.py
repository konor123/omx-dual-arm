#!/usr/bin/env python3
"""Write omx_floor_guard/points.npz from the upstream OMX-F meshes.

    python3 tools/make_points.py <open_manipulator_description>/meshes/omx_f

For every link that can move up or down, the mesh vertices that are extreme in
one of DIRECTIONS directions are kept. The lowest point of a link above a flat
floor is always one of its extreme vertices, so the kept points give the same
height as the whole mesh to within the check below.
"""
import argparse
import os
import sys

import numpy as np

# link frame index (as in omx_collision_guard.model.frames) -> mesh file
MESHES = {
    2: 'follower_03_middle_verticle.stl',
    3: 'follower_04_middle_horizontal.stl',
    4: 'follower_05_tip.stl',
    5: 'follower_06_pan_Revised.stl',
    6: 'follower_07_gripper_motorized.stl',
    7: 'follower_08_gripper_gear.stl',
}
DIRECTIONS = 4000
CHECK_DIRECTIONS = 20000
MAX_ERROR = 0.0001   # m


def read_stl(path):
    """Unique vertices (K, 3) of a binary STL, in metres."""
    with open(path, 'rb') as f:
        raw = f.read()
    count = int(np.frombuffer(raw[80:84], '<u4')[0])
    if len(raw) != 84 + 50 * count:
        raise ValueError(f'{path} is not a binary STL.')
    tri = np.frombuffer(raw[84:], dtype=np.dtype(
        [('normal', '<f4', 3), ('v', '<f4', (3, 3)), ('attr', '<u2')]))
    return np.unique(tri['v'].reshape(-1, 3).astype(float), axis=0) * 0.001


def sphere(n, seed=None):
    """n unit vectors spread over the sphere."""
    if seed is not None:
        v = np.random.default_rng(seed).normal(size=(n, 3))
        return v / np.linalg.norm(v, axis=1, keepdims=True)
    k = np.arange(n) + 0.5
    polar = np.arccos(1 - 2 * k / n)
    azimuth = np.pi * (1 + 5 ** 0.5) * k
    return np.stack([np.cos(azimuth) * np.sin(polar),
                     np.sin(azimuth) * np.sin(polar), np.cos(polar)], axis=1)


def extreme(vertices, directions):
    return np.unique(np.argmax(vertices @ directions.T, axis=0))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('meshes', help='open_manipulator_description/meshes/omx_f')
    parser.add_argument('--out', default=os.path.join(
        os.path.dirname(__file__), '..', 'omx_floor_guard', 'points.npz'))
    args = parser.parse_args()

    out = {}
    for frame, name in MESHES.items():
        vertices = read_stl(os.path.join(args.meshes, name))
        kept = vertices[extreme(vertices, sphere(DIRECTIONS))]
        check = sphere(CHECK_DIRECTIONS, seed=frame)
        error = np.max(np.max(vertices @ check.T, axis=0) - np.max(kept @ check.T, axis=0))
        print(f'link{frame}: {len(vertices)} vertices, {len(kept)} kept, '
              f'largest error {error * 1000:.4f} mm')
        if error > MAX_ERROR:
            sys.exit(f'link{frame}: kept points miss the mesh by {error * 1000:.3f} mm.')
        out[f'link{frame}'] = kept
    np.savez_compressed(args.out, **out)
    print(f'wrote {os.path.normpath(args.out)}')


if __name__ == '__main__':
    main()
