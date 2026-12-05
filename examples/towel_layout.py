#!/usr/bin/env python3
"""Reach, gripper pitch, arm gap and joint load for the side-by-side towel layout.

Both followers face +Y with their joint-1 axes at (-S/2, 0) and (+S/2, 0).
The towel (width X by depth Y) is centred on x = 0 with its near edge at y = near_y.
Fold 1: both arms pull the far edge onto the near edge together (mirror).
Fold 2: one arm at a time carries its outer side edge 2/3 of the width inward.

Lengths are in mm and angles in degrees. Self-collision with the arm's own base
uses the capsule model of omx_collision_guard, which is larger than the real parts.
The PLAN.md values (sections 3.2 and 3.5) come from the defaults:

    python3 examples/towel_layout.py --spacing 270 --width 300 --depth 215 --near-y 150 --step 1
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'omx_collision_guard'))
from omx_collision_guard.distance import clearance, segment_distance  # noqa: E402
from omx_collision_guard.model import Arm  # noqa: E402

J2 = np.array([0.0, 0.0975])
LINK2 = np.array([0.0415, 0.11315])
L2 = float(np.linalg.norm(LINK2))
L3 = 0.162
TIP = 0.123
OFF = math.atan2(LINK2[0], LINK2[1])
LIMITS = {2: (math.radians(-107.05), math.radians(95.0)), 3: (math.radians(-90.0), math.radians(96.0))}
J4_LIMIT = math.radians(100.0)
MAT_Z = 5.0
PITCHES = range(0, 91, 5)

MASSES = [(0.08722, np.array([0.01809, 0.09901])), (0.08376, np.array([0.08740, -0.00358])),
          (0.02998, np.array([0.02323, 0.00598])), (0.04381, np.array([0.0287 + 0.02807, 0.01353])),
          (2 * 0.01209, np.array([0.0582 + 0.01616, 0.0]))]
STALL = np.array([1.5, 1.5, 0.60])

ME = Arm('me', (0, 0, 0), 0)
BASE = [i for i, n in enumerate(ME.names) if n == 'base']
DISTAL = [i for i, n in enumerate(ME.names) if n in ('forearm', 'wrist', 'gripper', 'finger')]


def ik(r, z, pitch):
    """(q2, q3, q4) that put the fingertip at reach r, height z (m), gripper pitched down by pitch."""
    px, pz = r - TIP * math.cos(pitch), z + TIP * math.sin(pitch)
    dx, dz = px - J2[0], pz - J2[1]
    d = math.hypot(dx, dz)
    if d > L2 + L3 or d < abs(L2 - L3):
        return []
    beta = math.acos(max(-1.0, min(1.0, (L2 ** 2 + d ** 2 - L3 ** 2) / (2 * L2 * d))))
    phi = math.atan2(dx, dz)
    out = []
    for s in (1, -1):
        t2 = phi - s * beta
        q2 = t2 - OFF
        x3, z3 = J2[0] + L2 * math.sin(t2), J2[1] + L2 * math.cos(t2)
        a3 = math.atan2(-(pz - z3), px - x3)
        q3 = (a3 - q2 + math.pi) % (2 * math.pi) - math.pi
        q4 = (pitch - a3 + math.pi) % (2 * math.pi) - math.pi
        if (LIMITS[2][0] <= q2 <= LIMITS[2][1] and LIMITS[3][0] <= q3 <= LIMITS[3][1]
                and abs(q4) <= J4_LIMIT and z3 > 0.03):
            out.append((q2, q3, q4))
    return out


def rot(a, v):
    c, s = math.cos(a), math.sin(a)
    return np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1]])


def torques(q2, q3, q4, load_kg):
    a2, a3, a4 = q2, q2 + q3, q2 + q3 + q4
    p3 = J2 + rot(a2, LINK2)
    p4 = p3 + rot(a3, np.array([L3, 0.0]))
    pts = [(MASSES[0][0], J2 + rot(a2, MASSES[0][1])), (MASSES[1][0], p3 + rot(a3, MASSES[1][1]))]
    pts += [(m, p4 + rot(a4, c)) for m, c in MASSES[2:]]
    pts.append((load_kg, p4 + rot(a4, np.array([TIP, 0.0]))))
    g = 9.81
    return np.array([sum(m * g * (p[0] - J2[0]) for m, p in pts),
                     sum(m * g * (p[0] - p3[0]) for m, p in pts[1:]),
                     sum(m * g * (p[0] - p4[0]) for m, p in pts[2:])])


def base_gap(q):
    a, b = ME.segments(np.array([q]))
    a, b = a[0], b[0]
    return min(1000 * (segment_distance(a[i], b[i], a[k], b[k]) - ME.radii[i] - ME.radii[k])
               for i in DISTAL for k in BASE)


class Layout:

    def __init__(self, spacing, width, depth, near_y, inset, grasp, pitches=PITCHES):
        self.S, self.W, self.D, self.yn = spacing, width, depth, near_y
        self.inset, self.grasp, self.P = inset, grasp, list(pitches)
        self.arms = {'L': Arm('l', (-spacing / 2000, 0, 0), 90), 'R': Arm('r', (spacing / 2000, 0, 0), 90)}

    def local(self, x, y, side):
        bx = -self.S / 2 if side == 'L' else self.S / 2
        return y, -(x - bx)

    def reach(self, x, y, side):
        return math.hypot(*self.local(x, y, side))

    def joint1(self, x, y, side):
        f, l = self.local(x, y, side)
        return abs(math.degrees(math.atan2(l, f)))

    def fold1(self):
        """Grasp and release of the left arm in fold 1 (the right arm mirrors)."""
        x = -self.W / 2 + self.inset
        return (x, self.yn + self.D - self.grasp), (x, self.yn + self.grasp)

    def fold2(self):
        """Grasp and release of the left arm in fold 2, on the middle line of the half-folded towel."""
        y = self.yn + self.D / 4
        return (-self.W / 2 + self.grasp, y), (-self.W / 2 + 2 * self.W / 3 - self.grasp, y)

    def q_at(self, x, y, z, pitch, side):
        f, l = self.local(x, y, side)
        sol = ik(math.hypot(f, l) / 1000, z / 1000, math.radians(pitch))
        return None if not sol else [math.atan2(l, f), *sol[0], 0.0, 0.0]

    def pitches(self, x, y, z, side):
        return [p for p in self.P if (q := self.q_at(x, y, z, p, side)) is not None and base_gap(q) >= 0]

    def pose(self, x, y, z, side, prefer):
        for p in prefer:
            q = self.q_at(x, y, z, p, side)
            if q is not None and base_gap(q) >= 0:
                return q
        return None

    def path(self, a, b, steps):
        lift = 0.33 * math.dist(a, b)
        for i in range(steps + 1):
            u = i / steps
            yield a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u, MAT_Z + lift * math.sin(math.pi * u)

    def path_pitches(self, a, b, steps, side):
        common, reachable = set(self.P), True
        for x, y, z in self.path(a, b, steps):
            ps = set(self.pitches(x, y, z, side))
            reachable &= bool(ps)
            common &= ps
        return reachable, sorted(common)


def span(ps):
    return f'{ps[0]:g}-{ps[-1]:g} deg' if ps else 'none'


def pitch_list(step):
    n = round(90 / step)
    if step <= 0 or abs(n * step - 90) > 1e-9:
        raise SystemExit('--step must divide 90')
    return [round(i * step, 6) for i in range(n + 1)]


def reach_table():
    print('Reach on the mat (fingertip 5 mm above the board), no contact with the own base, joint 4 within +-100 deg')
    for j1 in (0, 45):
        cells = []
        for p in (30, 45, 60, 90):
            rs = []
            for r in range(60, 420, 2):
                sol = ik(r / 1000, MAT_Z / 1000, math.radians(p))
                if sol and base_gap([math.radians(j1), *sol[0], 0.0, 0.0]) >= 0:
                    rs.append(r)
            cells.append(f'{p} deg: {rs[0]}-{rs[-1]} mm' if rs else f'{p} deg: none')
        print(f'  joint 1 {j1:2d} deg  ' + '  '.join(cells))


def pair_gap(lay, a, b, steps):
    """Smallest gap between the two arms carrying fold 1 together (the right arm mirrors the left)."""
    prefer = (60, 55, 50, 65, 45, 70, 40, 75, 35, 30, 80, 85, 90)
    gaps = []
    for x, y, z in lay.path(a, b, steps):
        ql, qr = lay.pose(x, y, z, 'L', prefer), lay.pose(-x, y, z, 'R', prefer)
        if ql is not None and qr is not None:
            gaps.append(clearance(lay.arms['L'], np.array([ql]), lay.arms['R'], np.array([qr]))[0] * 1000)
    return min(gaps) if gaps else None


def wait_gaps(lay, wait):
    """Gaps from the left arm's fold 2 sweep to the right arm waiting at three places: [(name, gap or None)]."""
    g2, r2 = lay.fold2()
    ym = g2[1]
    sweep = [lay.pose(x, y, z, 'L', (60, 55, 50, 45, 40, 35, 30, 65, 70)) for x, y, z in lay.path(g2, r2, 30)]
    sweep = np.array([q for q in sweep if q is not None])
    waits = (('in front of its own base (y %.0f, z %.0f)' % tuple(wait), lay.S / 2, wait[0], wait[1]),
             ('above its own side edge (z 120)', lay.W / 2 - lay.grasp, ym, 120.0),
             ('on the mat at its side edge', lay.W / 2 - lay.grasp, ym, MAT_Z))
    out = []
    for name, x, y, z in waits:
        w = lay.pose(x, y, z, 'R', (60, 55, 50, 65, 70, 45, 75, 80, 85, 90))
        gap = None if w is None or not len(sweep) else \
            clearance(lay.arms['L'], sweep, lay.arms['R'], np.array([w]))[0] * 1000
        out.append((name, gap))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--spacing', type=float, default=270.0, help='distance between the two joint-1 axes')
    parser.add_argument('--width', type=float, default=300.0, help='towel width along X')
    parser.add_argument('--depth', type=float, default=215.0, help='towel depth along Y')
    parser.add_argument('--near-y', type=float, default=150.0, help='Y of the towel edge nearest the bases')
    parser.add_argument('--inset', type=float, default=30.0, help='fold 1 grasp point inset from the corner along X')
    parser.add_argument('--grasp', type=float, default=15.0, help='grasp depth inside the edge')
    parser.add_argument('--wait', type=float, nargs=2, default=(150.0, 120.0), metavar=('Y', 'Z'),
                        help='fingertip of the waiting arm in front of its own base')
    parser.add_argument('--step', type=float, default=5.0, help='gripper pitch step in degrees (must divide 90)')
    parser.add_argument('--no-table', action='store_true', help='skip the reach table')
    a = parser.parse_args()

    lay = Layout(a.spacing, a.width, a.depth, a.near_y, a.inset, a.grasp, pitch_list(a.step))
    far_y = a.near_y + a.depth
    print(f'Spacing {a.spacing:.0f}, towel {a.width:.0f} x {a.depth:.0f}, near edge y {a.near_y:.0f}, '
          f'far edge y {far_y:.0f}, grasp inset {a.inset:.0f} from the corner and {a.grasp:.0f} inside the edge')
    if not a.no_table:
        reach_table()

    g1, r1 = lay.fold1()
    ok1, pitch1 = lay.path_pitches(g1, r1, 40, 'L')
    print('Fold 1 (both arms, left arm shown)')
    print(f'  grasp ({g1[0]:.0f}, {g1[1]:.0f}) reach {lay.reach(*g1, "L"):.0f}, pitch {span(lay.pitches(*g1, MAT_Z, "L"))}')
    print(f'  release ({r1[0]:.0f}, {r1[1]:.0f}) reach {lay.reach(*r1, "L"):.0f}, pitch {span(lay.pitches(*r1, MAT_Z, "L"))}')
    print(f'  hand travel {g1[1] - r1[1]:.0f}, every path point reachable {ok1}, one pitch for the whole path {span(pitch1)}')
    gap = pair_gap(lay, g1, r1, 40)
    print(f'  gap between the two arms moving together: {gap:.0f}' if gap is not None else '  gap: no common pose')

    g2, r2 = lay.fold2()
    ok2, pitch2 = lay.path_pitches(g2, r2, 30, 'L')
    print('Fold 2 (left arm shown, right arm mirrors)')
    print(f'  grasp ({g2[0]:.0f}, {g2[1]:.0f}) reach {lay.reach(*g2, "L"):.0f}, pitch {span(lay.pitches(*g2, MAT_Z, "L"))}')
    print(f'  release ({r2[0]:.0f}, {r2[1]:.0f}) reach {lay.reach(*r2, "L"):.0f}, pitch {span(lay.pitches(*r2, MAT_Z, "L"))}')
    print(f'  hand travel {r2[0] - g2[0]:.0f}, every path point reachable {ok2}, one pitch for the whole path {span(pitch2)}')
    j1 = [lay.joint1(x, y, 'L') for x, y, _ in lay.path(g2, r2, 30)]
    print(f'  joint 1 turns {min(j1):.0f} to {max(j1):.0f} deg')
    for name, gap in wait_gaps(lay, a.wait):
        print(f'  gap to the right arm waiting {name}: ' + ('no pose' if gap is None else f'{gap:.0f}'))

    print('Static load, % of stall torque at 12 V [joint 2, 3, 4]: empty / 50 g / 100 g held by one arm')
    far = min(pitch1, key=lambda p: abs(p - 45)) if pitch1 else 45
    for name, (x, y, p) in (('fold 1 grasp at the far edge', (*g1, far)),
                            ('fold 1 release', (*r1, 60)),
                            ('fold 2 release', (*r2, 45))):
        q = lay.q_at(x, y, MAT_Z, p, 'L')
        if q is None:
            print(f'  {name} (pitch {p:g}): no pose')
            continue
        loads = [np.round(100 * np.abs(torques(*q[1:4], kg)) / STALL).astype(int).tolist() for kg in (0.0, 0.05, 0.1)]
        print(f'  {name} (reach {lay.reach(x, y, "L"):.0f}, pitch {p:g}): ' + ' / '.join(str(v) for v in loads))


if __name__ == '__main__':
    main()
