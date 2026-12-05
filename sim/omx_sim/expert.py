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


class HalfFoldExpert:

    def __init__(self, kin, corners_xy: dict, rng=None, speed=1.0, pitch=55.0, jitter_mm=0.0,
                 inset_mm=INSET_MM, grasp_mm=GRASP_MM, place_shift_mm=0.0, retreat_mm=60.0,
                 grasp_z_mm=12.0, place_z_mm=14.0):
        """corners_xy: {'near_left': (x, y), ...} in metres, from the towel as it lies."""
        self.kin = kin
        self.pitch = pitch
        rng = rng or np.random.default_rng()
        c = {k: np.asarray(v, float)[:2] for k, v in corners_xy.items()}
        grasp, place = [], []
        for side, other in (('left', 'right'), ('right', 'left')):
            far, near = c[f'far_{side}'], c[f'near_{side}']
            along = c[f'far_{other}'] - far
            along /= np.linalg.norm(along)
            down = near - far
            depth = np.linalg.norm(down)
            down /= depth
            g = far + along * inset_mm / 1000 + down * grasp_mm / 1000
            p = near + (c[f'near_{other}'] - near) / np.linalg.norm(c[f'near_{other}'] - near) * inset_mm / 1000 \
                - down * (grasp_mm - place_shift_mm) / 1000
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
        p = math.radians(pitch)
        withdraw = retreat_mm / 1000
        out = at(place - np.array([0.0, withdraw * math.cos(p)]), pz + withdraw * math.sin(p))
        self.segments = [
            Segment(2.5 * s, 'joint', None, hover, CLOSED, OPEN),
            Segment(1.0 * s, 'line', hover, at(grasp, gz), OPEN, OPEN),
            Segment(0.7 * s, 'line', at(grasp, gz), at(grasp, gz), OPEN, CLOSED),
            Segment(0.7 * s, 'line', at(grasp, gz), at(grasp, 0.045), CLOSED, CLOSED),
            Segment(3.0 * s, 'arc', at(grasp, 0.045), at(place, 0.030), CLOSED, CLOSED, lift=0.33 * travel - 0.03),
            Segment(0.8 * s, 'line', at(place, 0.030), at(place, pz), CLOSED, CLOSED),
            Segment(0.6 * s, 'line', at(place, pz), at(place, pz), CLOSED, OPEN),
            # The fingers point into the fold, under the top layer: slide out along the gripper
            # axis first, then go up.
            Segment(1.0 * s, 'line', at(place, pz), out, OPEN, OPEN),
            Segment(1.0 * s, 'line', out, at(out[:, :2], 0.090), OPEN, OPEN),
            Segment(0.8 * s, 'line', at(out[:, :2], 0.090), at(out[:, :2], 0.090), OPEN, OPEN),
        ]
        self.duration = sum(seg.duration for seg in self.segments)
        self.start_q = np.tile(START_POSE, 2)
        self.hover_q = self._solve(hover, OPEN)
        if self.hover_q is None:
            raise ValueError('hover pose out of reach')
        self.last = self.start_q.copy()

    def _solve(self, tips, grip):
        out = []
        for k, arm in enumerate(('left', 'right')):
            q = None
            for pitch in (self.pitch, self.pitch - 5, self.pitch + 5, self.pitch - 10, self.pitch + 10):
                q = self.kin[arm].solve(tips[k], pitch, gripper=grip)
                if q is not None:
                    break
            if q is None:
                return None
            out.append(q)
        return np.concatenate(out)

    def __call__(self, t: float) -> np.ndarray:
        """12 leader targets at time t (s) from the start of the episode."""
        for seg in self.segments:
            if t <= seg.duration:
                break
            t -= seg.duration
        else:
            return self.last
        u = smooth(t / seg.duration)
        grip = seg.grip0 + (seg.grip1 - seg.grip0) * u
        if seg.kind == 'joint':
            q = self.start_q + (self.hover_q - self.start_q) * u
            q[[5, 11]] = grip
        else:
            tips = seg.start + (seg.end - seg.start) * u
            if seg.kind == 'arc':
                tips[:, 2] += seg.lift * math.sin(math.pi * u)
            q = self._solve(tips, grip)
            if q is None:
                return self.last
        self.last = q
        return q
