#!/usr/bin/env python3
"""Reach of the fold sequence when the spread towel is moved off its marked spot (PLAN.md stage 7).

The towel is shifted by (dx, dy) and turned by theta (counter-clockwise, deg) about the
centre of its marked spot. Uses the layout and arm model of towel_layout.py.

c0: for each offset, whether every point of the four carries (fold 1 left and right,
    fold 2 left and right) has a gripper pitch with no contact with the arm's own base,
    whether one pitch serves each whole carry, and the largest joint-1 angle.
c1: for the eight corners of (dx +-X, dy +-Y, theta +-T), the steepest pitch that reaches
    six points 15 mm inside the long edges (corners 30 mm in and the middle) with joint 1
    within +-45 deg, and which arm can drag the middle of the near long edge back to its
    marked point along a straight line at the mat with the gripper vertical.

    python3 examples/towel_offset_check.py c0 --step 1
    python3 examples/towel_offset_check.py c1 --c1-offset 60 30 30
"""
import argparse
import math
from itertools import product

from towel_layout import MAT_Z, Layout, pitch_list


def world(lay, u, v, dx, dy, theta):
    t = math.radians(theta)
    cx, cy = dx, lay.yn + lay.D / 2 + dy
    return cx + u * math.cos(t) - v * math.sin(t), cy + u * math.sin(t) + v * math.cos(t)


def joint1(lay, x, y, side):
    f, l = lay.local(x, y, side)
    return abs(math.degrees(math.atan2(l, f)))


def carries(lay, dx, dy, theta):
    w = lambda u, v: world(lay, u, v, dx, dy, theta)  # noqa: E731
    W, D, c, g = lay.W, lay.D, lay.inset, lay.grasp
    return {
        'fold1 L': (w(-W / 2 + c, D / 2 - g), w(-W / 2 + c, -D / 2 + g), 'L'),
        'fold1 R': (w(W / 2 - c, D / 2 - g), w(W / 2 - c, -D / 2 + g), 'R'),
        'fold2 L': (w(-W / 2 + g, -D / 4), w(-W / 2 + 2 * W / 3 - g, -D / 4), 'L'),
        'fold2 R': (w(W / 2 - g, -D / 4), w(W / 2 - 2 * W / 3 + g, -D / 4), 'R'),
    }


def span(s):
    s = sorted(s)
    return f'{s[0]}-{s[-1]}' if s else '-'


def c0(lay):
    print('offset: every point reachable / one pitch per carry / largest joint 1 (deg) / one-pitch range per carry (X = a point unreachable)')
    grids = (('dx', [(d, 0, 0) for d in (-60, -40, -20, 0, 20, 40, 60)]),
             ('dy', [(0, d, 0) for d in (-30, -20, -10, 10, 20, 30)]),
             ('theta', [(0, 0, t) for t in (-30, -20, -15, -10, -5, 5, 10, 15, 20, 30)]),
             ('combined', [(sx * 20, sy * 10, st * 10) for sx in (-1, 1) for sy in (-1, 1) for st in (-1, 1)]))
    for label, grid in grids:
        print(f'--- {label}')
        for dx, dy, th in grid:
            res = {}
            for name, (p0, p1, side) in carries(lay, dx, dy, th).items():
                ok, common = lay.path_pitches(p0, p1, 24, side)
                j1 = max(joint1(lay, x, y, side) for x, y, _ in lay.path(p0, p1, 24))
                res[name] = (ok, common, j1)
            reach = all(r[0] for r in res.values())
            one = all(r[1] for r in res.values())
            j1max = max(r[2] for r in res.values())
            detail = '  '.join(f'{k}: {span(r[1]) if r[0] else "X"}' for k, r in res.items())
            print(f'dx {dx:+4.0f} dy {dy:+4.0f} theta {th:+4.0f}: reach {str(reach):5} one pitch {str(one):5} '
                  f'joint 1 {j1max:3.0f}  {detail}')


def c1(lay, offset):
    ox, oy, ot = offset
    v_edge = lay.D / 2 - lay.grasp
    u_pts = (-(lay.W / 2 - lay.inset), 0.0, lay.W / 2 - lay.inset)

    def available(x, y, side):
        if joint1(lay, x, y, side) > 45:
            return set()
        return set(lay.pitches(x, y, MAT_Z, side))

    print(f'steepest pitch reaching the near and far long edge (left, middle, right), joint 1 within +-45 deg; '
          f'arms that drag the near-edge middle back with the gripper vertical')
    for dx, dy, th in product((-ox, ox), (-oy, oy), (-ot, ot)):
        best = {}
        for name, v in (('near', -v_edge), ('far', v_edge)):
            row = []
            for u in u_pts:
                x, y = world(lay, u, v, dx, dy, th)
                ps = available(x, y, 'L') | available(x, y, 'R')
                row.append(str(max(ps)) if ps else '-')
            best[name] = row
        start = world(lay, 0.0, -v_edge, dx, dy, th)
        end = world(lay, 0.0, -v_edge, 0, 0, 0)
        arms = [side for side in ('L', 'R')
                if all(90 in available(start[0] + (end[0] - start[0]) * i / 24,
                                       start[1] + (end[1] - start[1]) * i / 24, side) for i in range(25))]
        print(f'dx {dx:+4.0f} dy {dy:+4.0f} theta {th:+4.0f}: near {best["near"]}  far {best["far"]}  '
              f'drag back: {", ".join(arms) if arms else "none"}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('check', choices=('c0', 'c1'))
    parser.add_argument('--spacing', type=float, default=270.0)
    parser.add_argument('--width', type=float, default=300.0)
    parser.add_argument('--depth', type=float, default=215.0)
    parser.add_argument('--near-y', type=float, default=150.0)
    parser.add_argument('--inset', type=float, default=30.0)
    parser.add_argument('--grasp', type=float, default=15.0)
    parser.add_argument('--step', type=float, default=5.0, help='gripper pitch step in degrees (must divide 90)')
    parser.add_argument('--c1-offset', type=float, nargs=3, default=(60.0, 30.0, 30.0), metavar=('DX', 'DY', 'THETA'))
    a = parser.parse_args()
    lay = Layout(a.spacing, a.width, a.depth, a.near_y, a.inset, a.grasp, pitch_list(a.step))
    print(f'Spacing {a.spacing:.0f}, towel {a.width:.0f} x {a.depth:.0f}, marked near edge y {a.near_y:.0f}, '
          f'grasp inset {a.inset:.0f}, grasp depth {a.grasp:.0f}')
    if a.check == 'c0':
        c0(lay)
    else:
        c1(lay, a.c1_offset)


if __name__ == '__main__':
    main()
