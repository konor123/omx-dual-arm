"""Operator input for the two leader shadows: keys and sliders -> 12 leader joint targets.

Pure Python (no GUI), so it can be tested. teleop.py wires it to a Tk window.

Keys move the fingertip in the work-table frame (mm) with the gripper tilt held,
through examples/towel_layout.ik; sliders set joints directly.
"""
from __future__ import annotations

import numpy as np

from .scene import ARMS, RANGE, START_POSE, JOINTS

STEP_MM = 5.0
GRIP_STEP = 0.1
PITCH_STEP = 5.0
JOINT_STEP = 0.05

# key -> (arm, action, value). Actions: move (dx, dy, dz) mm, grip delta, pitch delta, joint5 delta.
KEYMAP = {
    # left arm
    'w': ('left', 'move', (0, 1, 0)), 's': ('left', 'move', (0, -1, 0)),
    'a': ('left', 'move', (-1, 0, 0)), 'd': ('left', 'move', (1, 0, 0)),
    'r': ('left', 'move', (0, 0, 1)), 'f': ('left', 'move', (0, 0, -1)),
    'q': ('left', 'grip', 1), 'e': ('left', 'grip', -1),
    'z': ('left', 'pitch', 1), 'x': ('left', 'pitch', -1),
    'c': ('left', 'joint5', 1), 'v': ('left', 'joint5', -1),
    # right arm
    'i': ('right', 'move', (0, 1, 0)), 'k': ('right', 'move', (0, -1, 0)),
    'j': ('right', 'move', (-1, 0, 0)), 'l': ('right', 'move', (1, 0, 0)),
    'p': ('right', 'move', (0, 0, 1)), 'semicolon': ('right', 'move', (0, 0, -1)),
    'u': ('right', 'grip', 1), 'o': ('right', 'grip', -1),
    'n': ('right', 'pitch', 1), 'm': ('right', 'pitch', -1),
    'comma': ('right', 'joint5', 1), 'period': ('right', 'joint5', -1),
}

KEY_HELP = [
    ('동작', '왼팔 리더', '오른팔 리더'),
    ('손끝 앞 / 뒤 (+Y / −Y)', 'W / S', 'I / K'),
    ('손끝 왼쪽 / 오른쪽 (−X / +X)', 'A / D', 'J / L'),
    ('손끝 위 / 아래 (+Z / −Z)', 'R / F', 'P / ;'),
    ('그리퍼 열기 / 닫기', 'Q / E', 'U / O'),
    ('그리퍼 더 숙이기 / 덜 숙이기', 'Z / X', 'N / M'),
    ('손목(5번 관절) 돌리기', 'C / V', ', / .'),
    ('두 팔 거울 모드 켜기·끄기 (왼팔 키로 두 팔)', 'Tab', ''),
    ('두 리더를 수건 위 준비 자세로', '1', ''),
    ('두 리더를 시작 자세로', '0', ''),
    ('수건과 팔을 처음 상태로', 'Backspace (조작 창)', ''),
]


def ready_pose(kin, pitch=55.0):
    """Both fingertips 100 mm above the half-fold grasp line, gripper open (12 values)."""
    out = []
    for arm in ARMS:
        x = -0.120 if arm == 'left' else 0.120
        q = kin[arm].solve((x, 0.260, 0.100), pitch, gripper=0.8)
        if q is None:
            raise ValueError(f'ready pose of {arm} is out of reach')
        out.append(q)
    return np.concatenate(out)


class LeaderInput:

    def __init__(self, kin, start=None):
        self.kin = kin
        self.q = np.tile(START_POSE, 2) if start is None else np.array(start, float)
        self.pitch = {a: 55.0 for a in ARMS}
        self.mirror = False
        self.message = ''

    def _arm(self, arm):
        k = ARMS.index(arm)
        return slice(6 * k, 6 * k + 6)

    def set_joint(self, index: int, value: float):
        joint = JOINTS[index % 6]
        lo, hi = RANGE[joint]
        self.q[index] = min(hi, max(lo, float(value)))

    def set_all(self, q12):
        for i, v in enumerate(q12):
            self.set_joint(i, v)

    def key(self, keysym: str) -> bool:
        """Apply one key press. Returns True if the targets changed."""
        k = keysym.lower()
        if k == 'tab':
            self.mirror = not self.mirror
            self.message = f'거울 모드 {"켬" if self.mirror else "끔"}'
            return False
        if k == '0':
            self.q = np.tile(START_POSE, 2)
            self.message = '시작 자세'
            return True
        if k == '1':
            try:
                self.q = ready_pose(self.kin, 55.0)
                self.pitch = {a: 55.0 for a in ARMS}
                self.message = '준비 자세'
            except ValueError as e:
                self.message = str(e)
                return False
            return True
        if k not in KEYMAP:
            return False
        arm, action, value = KEYMAP[k]
        arms = [arm]
        if self.mirror and arm == 'left':
            arms = ['left', 'right']
        changed = False
        for a in arms:
            v = value
            if a != arm and action == 'move':
                v = (-value[0], value[1], value[2])
            changed |= self._apply(a, action, v)
        return changed

    def _apply(self, arm, action, value) -> bool:
        s = self._arm(arm)
        q = self.q[s].copy()
        if action == 'grip':
            self.set_joint(s.start + 5, q[5] + GRIP_STEP * value)
            return True
        if action == 'joint5':
            self.set_joint(s.start + 4, q[4] + JOINT_STEP * value)
            return True
        kin = self.kin[arm]
        tip = kin.point(q)
        pitch = self.pitch[arm]
        if action == 'pitch':
            pitch = min(90.0, max(0.0, pitch + PITCH_STEP * value))
        else:
            tip = tip + np.array(value, float) * STEP_MM / 1000.0
        new = kin.solve(tip, pitch, joint5=q[4], gripper=q[5])
        if new is None:
            self.message = f'{arm}: 닿지 않는 자리입니다 (손끝 {np.round(tip * 1000)} mm, 숙임 {pitch:.0f}°)'
            return False
        self.pitch[arm] = pitch
        self.q[s] = new
        self.message = f'{arm}: 손끝 {np.round(kin.tcp(new) * 1000)} mm, 숙임 {pitch:.0f}°'
        return True


def ramp(current, target, max_step):
    """Move current toward target by at most max_step per joint."""
    current = np.asarray(current, float)
    return current + np.clip(np.asarray(target, float) - current, -max_step, max_step)
