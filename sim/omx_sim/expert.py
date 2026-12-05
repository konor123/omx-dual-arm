"""Scripted half fold (T1) on the leaders, to collect demonstrations quickly.

Follows PLAN.md 3.3 and docs/fold_guide: both hands take the far edge 30 mm in from
the corners and 15 mm in from the edge, lift, carry towards the operator with a
sine lift, lay it on the near edge, open and back off. Gripper tilt stays at one
value (45-60 deg, PLAN.md 3.2). The script reads the true corner positions from
the simulation (what a person sees), so a shifted towel is folded where it lies.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .scene import START_POSE

INSET_MM = 30.0     # grasp: in from the corner along the edge
GRASP_MM = 15.0     # grasp: in from the far edge
OPEN = 0.8
CLOSED = 0.0


def smooth(u):
    u = min(max(u, 0.0), 1.0)
    return u * u * (3 - 2 * u)


@dataclass
class Segment:
    duration: float
    kind: str                  # 'joint' (joint-space from the start pose) or 'line' / 'arc' (fingertip)
    start: np.ndarray          # fingertip xyz (m) per arm, shape (2, 3); for 'joint' unused
    end: np.ndarray
    grip0: float
    grip1: float
    lift: float = 0.0          # extra sine lift for 'arc' (m)
    pitch0: float = 55.0       # gripper tilt (deg) at the start and end of the segment
    pitch1: float = 55.0


DT = 0.01                      # the path is solved and checked at 100 Hz
MAX_JUMP = 0.05                # rad per 10 ms on joints 1-4: more means an elbow flip or a bad solve


class HalfFoldExpert:
    """Leader targets for one half fold. Raises ValueError when the path is not feasible.

    Every point of the path is solved at construction at 100 Hz: it must be in reach,
    inside the policy gate ranges (kin.LIMITS4) and on one elbow branch (no step larger
    than MAX_JUMP). Near the operator the gripper tilts more (place pitch), since the
    arm cannot reach the near edge at a shallow tilt; the tilt changes smoothly in the carry.
    """

    def __init__(self, kin, corners_xy: dict, rng=None, speed=1.0, pitch=55.0, jitter_mm=0.0,
                 inset_mm=INSET_MM, grasp_mm=GRASP_MM, place_shift_mm=(40.0, 35.0), place_in_mm=(11.0, -8.0),
                 retreat_mm=40.0, grasp_z_mm=14.0, place_z_mm=22.0, place_pitch=None):
        """corners_xy: {'near_left': (x, y), ...} in metres, from the towel as it lies."""
        self.kin = kin
        self.pitch = pitch
        rng = rng or np.random.default_rng()
        c = {k: np.asarray(v, float)[:2] for k, v in corners_xy.items()}
        grasp, place = [], []
        if np.isscalar(place_shift_mm):
            place_shift_mm = (place_shift_mm, place_shift_mm)
        for k, (side, other) in enumerate((('left', 'right'), ('right', 'left'))):
            far, near = c[f'far_{side}'], c[f'near_{side}']
            along = c[f'far_{other}'] - far
            along /= np.linalg.norm(along)
            down = near - far
            depth = np.linalg.norm(down)
            down /= depth
            g = far + along * inset_mm / 1000 + down * grasp_mm / 1000
            inward = (c[f'near_{other}'] - near) / np.linalg.norm(c[f'near_{other}'] - near)
            # place_shift: the hanging corner trails the hand, so the hand overshoots towards
            # the operator; place_in moves it towards the middle. Found by trial (sim/README.md).
            p = near + inward * (inset_mm + place_in_mm[k]) / 1000 - down * (grasp_mm - place_shift_mm[k]) / 1000
            j = rng.uniform(-jitter_mm, jitter_mm, (2, 2)) / 1000 if jitter_mm else np.zeros((2, 2))
            grasp.append(g + j[0])
            place.append(p + j[1])
        grasp, place = np.array(grasp), np.array(place)

        def at(xy, z):
            return np.column_stack([xy, np.full(2, z)])

        s = 1.0 / speed
        travel = float(np.linalg.norm(grasp[0] - place[0]))
        gz, pz = grasp_z_mm / 1000, place_z_mm / 1000
        hover = at(grasp, 0.060)

        def out_of(pp):
            r = math.radians(pp)
            w = retreat_mm / 1000
            return at(place - np.array([0.0, w * math.cos(r)]), pz + w * math.sin(r))

        def segments(g, P):
            out = out_of(P)
            return [
                Segment(2.5 * s, 'joint', None, hover, CLOSED, OPEN, pitch0=g, pitch1=g),
                Segment(1.0 * s, 'line', hover, at(grasp, gz), OPEN, OPEN, pitch0=g, pitch1=g),
                Segment(0.7 * s, 'line', at(grasp, gz), at(grasp, gz), OPEN, CLOSED, pitch0=g, pitch1=g),
                Segment(0.7 * s, 'line', at(grasp, gz), at(grasp, 0.045), CLOSED, CLOSED, pitch0=g, pitch1=g),
                Segment(3.0 * s, 'arc', at(grasp, 0.045), at(place, 0.030), CLOSED, CLOSED,
                        lift=0.33 * travel - 0.03, pitch0=g, pitch1=P),
                Segment(0.8 * s, 'line', at(place, 0.030), at(place, pz), CLOSED, CLOSED, pitch0=P, pitch1=P),
                Segment(0.6 * s, 'line', at(place, pz), at(place, pz), CLOSED, OPEN, pitch0=P, pitch1=P),
                # The fingers point into the fold, under the top layer: slide out along the
                # gripper axis first, then go up.
                Segment(1.0 * s, 'line', at(place, pz), out, OPEN, OPEN, pitch0=P, pitch1=P),
                Segment(1.0 * s, 'line', out, at(out[:, :2], 0.090), OPEN, OPEN, pitch0=P, pitch1=P),
                Segment(0.8 * s, 'line', at(out[:, :2], 0.090), at(out[:, :2], 0.090), OPEN, OPEN,
                        pitch0=P, pitch1=P),
            ]

        self.start_q = np.tile(START_POSE, 2)
        # Grasp tilt closest to `pitch` (PLAN.md 3.2: 45-60 deg), then the shallowest place tilt
        # with which the whole path is feasible.
        grasp_pitches = [pitch + d for d in (0, -2.5, 2.5, -5, 5, -7.5, 7.5, -10, 10)]
        place_pitches = list(np.arange(0, 90.01, 2.5)) if place_pitch is None else [place_pitch]
        reason = 'grasp out of reach'
        for g in grasp_pitches:
            self.hover_q = self._solve(hover, OPEN, g)
            if self.hover_q is None:
                continue
            for P in (p for p in place_pitches if p >= g or place_pitch is not None):
                self.segments = segments(g, float(P))
                self.duration = sum(seg.duration for seg in self.segments)
                try:
                    self.path = self._build()
                except ValueError as e:
                    reason = f'place out of reach ({e})'
                    continue
                self.pitch, self.place_pitch = g, float(P)
                return
        raise ValueError(reason)

    def _solve(self, tips, grip, pitch, near=None):
        out = []
        for k, arm in enumerate(('left', 'right')):
            q = self.kin[arm].solve(tips[k], pitch, gripper=grip, near=None if near is None else near[6 * k:6 * k + 6])
            if q is None:
                return None
            out.append(q)
        return np.concatenate(out)

    def _at(self, t, last):
        for seg in self.segments:
            if t <= seg.duration:
                break
            t -= seg.duration
        u = smooth(t / seg.duration)
        grip = seg.grip0 + (seg.grip1 - seg.grip0) * u
        if seg.kind == 'joint':
            q = self.start_q + (self.hover_q - self.start_q) * u
            q[[5, 11]] = grip
            return q
        tips = seg.start + (seg.end - seg.start) * u
        if seg.kind == 'arc':
            tips[:, 2] += seg.lift * math.sin(math.pi * u)
        return self._solve(tips, grip, seg.pitch0 + (seg.pitch1 - seg.pitch0) * u, near=last)

    def _build(self):
        n = int(math.ceil(self.duration / DT)) + 1
        path = np.empty((n, 12))
        last = self.start_q
        for i in range(n):
            q = self._at(min(i * DT, self.duration), last)
            if q is None:
                raise ValueError(f'path out of reach at {i * DT:.2f} s')
            if i and np.abs((q - last)[[0, 1, 2, 3, 6, 7, 8, 9]]).max() > MAX_JUMP:
                raise ValueError(f'joint jump at {i * DT:.2f} s')
            path[i] = last = q
        return path

    def __call__(self, t: float) -> np.ndarray:
        """12 leader targets at time t (s) from the start of the episode."""
        x = min(max(t, 0.0), self.duration) / DT
        i = min(int(x), len(self.path) - 2)
        f = min(x - i, 1.0)
        return self.path[i] + (self.path[i + 1] - self.path[i]) * f
