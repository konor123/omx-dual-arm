#!/usr/bin/env python3
"""Largest towel for the side-by-side layout, under the limits of PLAN.md 3.2.

A towel fits when
  fold 1: one gripper pitch carries the far edge onto the near edge, every path point reachable
          without touching the arm's own base,
  fold 2: one gripper pitch carries the side edge 2/3 of the width inward, joint 1 stays within
          --joint1 degrees, and the moving arm stays --clearance away from the arm waiting in front of its base.
The geometry is that of examples/towel_layout.py. The gripper pitch is searched in --step degree
steps and the sizes are bisected to 0.1 mm.

    python3 examples/towel_size_limit.py            # the limit at the plan's layout
    python3 examples/towel_size_limit.py --check    # also every smaller towel on a grid
"""
import argparse
import math

import numpy as np

from towel_layout import Layout, base_gap, clearance, pitch_list

WAIT_PREFER = (60, 55, 50, 65, 70, 45, 75, 80, 85, 90)
SWEEP_PREFER = (60, 55, 50, 45, 40, 35, 30, 65, 70)


class Limits:

    def __init__(self, a):
        self.a = a
        self.pitches = pitch_list(a.step)

    def layout(self, width, depth, near_y=None):
        a = self.a
        return Layout(a.spacing, width, depth, a.near_y if near_y is None else near_y, a.inset, a.grasp, self.pitches)

    @staticmethod
    def fits_path(lay, a, b, steps, pitch):
        for x, y, z in lay.path(a, b, steps):
            q = lay.q_at(x, y, z, pitch, 'L')
            if q is None or base_gap(q) < 0:
                return False
        return True

    def one_pitch(self, lay, a, b, steps, every=False):
        """Pitches that hold for the whole path, nearest 45 deg first; the first one only unless every."""
        out = []
        for p in sorted(self.pitches, key=lambda p: (abs(p - 45), p)):
            if self.fits_path(lay, a, b, steps, p):
                out.append(p)
                if not every:
                    break
        return sorted(out)

    def fold1(self, width, depth, near_y=None, every=False):
        lay = self.layout(width, depth, near_y)
        return self.one_pitch(lay, *lay.fold1(), 40, every)

    def fold1_reachable(self, width, depth):
        lay = self.layout(width, depth)
        lay.P = list(range(0, 91))
        return lay.path_pitches(*lay.fold1(), 40, 'L')[0]

    def joint1(self, width, depth, near_y=None):
        lay = self.layout(width, depth, near_y)
        return max(lay.joint1(x, y, 'L') for x, y, _ in lay.path(*lay.fold2(), 30))

    def fold2(self, width, depth, near_y=None, every=False):
        """(pitches for the whole fold 2 path, joint 1 maximum, gap to the arm waiting in front of its base)."""
        lay = self.layout(width, depth, near_y)
        g, r = lay.fold2()
        pitches = self.one_pitch(lay, g, r, 30, every)
        sweep = [lay.pose(x, y, z, 'L', SWEEP_PREFER) for x, y, z in lay.path(g, r, 30)]
        sweep = np.array([q for q in sweep if q is not None])
        wait = lay.pose(self.a.spacing / 2, *self.a.wait, 'R', WAIT_PREFER)
        gap = float('nan') if wait is None or not len(sweep) else \
            clearance(lay.arms['L'], sweep, lay.arms['R'], np.array([wait]))[0] * 1000
        return pitches, self.joint1(width, depth, near_y), gap

    def near_y_for(self, width, depth):
        """Nearest towel placement that keeps joint 1 within the limit in fold 2 (never nearer than --near-y)."""
        a = self.a
        lateral = width / 6 - a.grasp + a.spacing / 2
        return max(a.near_y, lateral / math.tan(math.radians(a.joint1)) - depth / 4)

    def fits(self, width, depth, near_y=None, every=False):
        f1 = self.fold1(width, depth, near_y, every)
        f2, j1, gap = self.fold2(width, depth, near_y, every)
        ok = bool(f1) and bool(f2) and j1 <= self.a.joint1 + 1e-9 and gap >= self.a.clearance
        return ok, f1, f2, j1, gap


def bisect(pred, good, bad, tol=0.1):
    while abs(bad - good) > tol:
        mid = (good + bad) / 2
        if pred(mid):
            good = mid
        else:
            bad = mid
    return good


def span(ps):
    return f'{ps[0]:g}-{ps[-1]:g} deg' if ps else 'none'


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--spacing', type=float, default=270.0, help='distance between the two joint-1 axes')
    parser.add_argument('--near-y', type=float, default=150.0, help='Y of the towel edge nearest the bases')
    parser.add_argument('--inset', type=float, default=30.0, help='fold 1 grasp point inset from the corner along X')
    parser.add_argument('--grasp', type=float, default=15.0, help='grasp depth inside the edge')
    parser.add_argument('--wait', type=float, nargs=2, default=(150.0, 120.0), metavar=('Y', 'Z'),
                        help='fingertip of the waiting arm in front of its own base')
    parser.add_argument('--joint1', type=float, default=45.0, help='largest joint 1 turn in fold 2, degrees')
    parser.add_argument('--clearance', type=float, default=20.0, help='smallest gap to the waiting arm')
    parser.add_argument('--step', type=float, default=0.25, help='gripper pitch step in degrees (must divide 90)')
    parser.add_argument('--widths', type=float, nargs='*', default=[300.0, 360.0],
                        help='widths at which to print the fold 1 depth limit')
    parser.add_argument('--check', action='store_true', help='check every smaller towel on a grid')
    parser.add_argument('--min-width', type=float, default=260.0, help='smallest width of the --check grid')
    parser.add_argument('--min-depth', type=float, default=100.0, help='smallest depth of the --check grid')
    a = parser.parse_args()
    lim = Limits(a)

    print(f'Spacing {a.spacing:.0f}, near edge y {a.near_y:.0f}, grasp inset {a.inset:.0f} and {a.grasp:.0f}, '
          f'joint 1 within {a.joint1:g} deg, gap {a.clearance:g}, pitch step {a.step:g} deg')
    for w in a.widths:
        d = bisect(lambda d: bool(lim.fold1(w, d)), 100.0, 300.0)
        reach = bisect(lambda d: lim.fold1_reachable(w, d), 100.0, 320.0)
        print(f'Width {w:.0f}: fold 1 with one pitch up to depth {d:.1f} ({span(lim.fold1(w, d, every=True))}); '
              f'reachable when the pitch may change up to depth {reach:.1f}', flush=True)

    def width_limit(d):
        return bisect(lambda w: lim.joint1(w, d) <= a.joint1, 100.0, 1000.0)

    d = bisect(lambda d: bool(lim.fold1(width_limit(d), d)), 100.0, 300.0, 0.05)
    print(f'Both limits meet at width {width_limit(d):.1f} x depth {d:.1f}', flush=True)
    dm = math.floor(d)
    wm = math.floor(width_limit(dm))
    while lim.fits(wm, dm + 1)[0]:
        dm += 1
    while lim.fits(wm + 1, dm)[0]:
        wm += 1
    ok, f1, f2, j1, gap = lim.fits(wm, dm, every=True)
    print(f'Whole mm: {wm} x {dm} {"fits" if ok else "does not fit"}: fold 1 pitch {span(f1)}, '
          f'fold 2 pitch {span(f2)}, joint 1 up to {j1:.2f} deg, gap to the waiting arm {gap:.0f}')
    for w, dd in ((wm + 1, dm), (wm, dm + 1)):
        print(f'  {w} x {dd}: {"fits" if lim.fits(w, dd)[0] else "does not fit"}')

    if a.check:
        widths = sorted(set(np.arange(a.min_width, wm, 20.0).tolist() + [float(wm)]))
        depths = sorted(set(np.arange(a.min_depth, dm, 20.0).tolist() + [float(dm)]))
        print(f'Smaller towels, near edge at max({a.near_y:.0f}, the joint 1 limit): '
              f'widths {widths[0]:.0f}-{widths[-1]:.0f}, depths {depths[0]:.0f}-{depths[-1]:.0f}, step 20')
        bad, near = [], []
        for w in widths:
            for dd in depths:
                y = lim.near_y_for(w, dd)
                near.append(y)
                if not lim.fits(w, dd, y)[0]:
                    bad.append(f'{w:.0f} x {dd:.0f} (near edge {y:.0f})')
        print(f'  near edge y {min(near):.0f}-{max(near):.0f}; '
              + ('all fit' if not bad else 'do not fit: ' + ', '.join(bad)))


if __name__ == '__main__':
    main()
