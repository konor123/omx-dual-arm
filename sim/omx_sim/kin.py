"""Fingertip kinematics of one follower in the work-table frame (mm, degrees in the API).

Forward kinematics is omx_collision_guard.model (the URDF frames); inverse
kinematics is examples/towel_layout.ik, the one PLAN.md 3.2 and the fold guide use.
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

from . import REPO
from .scene import RANGE, TCP
from omx_collision_guard.layout import load as load_guard  # noqa: E402
from omx_collision_guard.model import frames  # noqa: E402

sys.path.insert(0, os.path.join(REPO, 'examples'))
from towel_layout import TIP, base_gap, ik  # noqa: E402


LIMITS4 = [RANGE[j] for j in ('joint1', 'joint2', 'joint3', 'joint4')]


class ArmKin:

    def __init__(self, base_t):
        self.base_t = np.asarray(base_t, float)
        self.base = self.base_t[:3, 3]
        yaw = math.atan2(self.base_t[1, 0], self.base_t[0, 0])
        self.yaw = yaw
        # joint-1 axis position (link0 origin + JOINT1_ORIGIN.x along the base x axis)
        self.axis_xy = (self.base_t @ np.array([-0.01125, 0, 0, 1]))[:2]

    def tcp(self, q6) -> np.ndarray:
        """Fingertip centre (end_effector_link) in metres."""
        f = frames(self.base_t, np.asarray(q6, float))[0, 5]
        return (f @ np.array([*TCP, 1.0]))[:3]

    def point(self, q6) -> np.ndarray:
        """The point solve() places: TIP (towel_layout) along the gripper from the joint-4 axis.

        It lies within about 3 mm of tcp(); use it to move the hand step by step without drift.
        """
        f = frames(self.base_t, np.asarray(q6, float))[0, 4]
        return f[:3, 3] + TIP * f[:3, 0]

    def pitch(self, q6) -> float:
        """Gripper tilt below horizontal, degrees."""
        f = frames(self.base_t, np.asarray(q6, float))[0, 5]
        x = f[:3, 0]
        return math.degrees(math.asin(max(-1.0, min(1.0, -x[2]))))

    def solve(self, xyz_m, pitch_deg, joint5=0.0, gripper=0.0, check_base=True, near=None):
        """Six joint values that put the fingertip at xyz (m) with the gripper tilted pitch_deg down.

        Returns None when the point is out of reach, outside the joint limits of PLAN.md 3.2
        or outside the policy gate ranges (RANGE, configs/dual_arm.example.yaml). Of the two
        elbow solutions the one closest to `near` (six joint values) is taken, else the first.
        """
        x, y, z = xyz_m
        dx, dy = x - self.axis_xy[0], y - self.axis_xy[1]
        # forward/lateral in the arm frame at joint1 = 0
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        fwd, lat = c * dx + s * dy, -s * dx + c * dy
        q1 = math.atan2(lat, fwd)
        r = math.hypot(fwd, lat)
        found = []
        for q2, q3, q4 in ik(r, z, math.radians(pitch_deg)):
            q = np.array([q1, q2, q3, q4, joint5, gripper])
            if not all(lo <= v <= hi for v, (lo, hi) in zip(q[:4], LIMITS4)):
                continue
            if not check_base or base_gap(list(q)) >= 0:
                found.append(q)
        if not found:
            return None
        if near is not None:
            return min(found, key=lambda q: float(np.abs(q[:4] - np.asarray(near)[:4]).max()))
        return found[0]


def arms_from_guard(guard_file: str) -> dict[str, ArmKin]:
    layout = load_guard(guard_file)
    return {name: ArmKin(arm.base_t) for name, arm in layout.arms.items()}
