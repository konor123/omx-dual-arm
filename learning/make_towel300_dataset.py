#!/usr/bin/env python3
"""300 x 300 mm 수건 개기 시험용 omx_dual LeRobot 데이터셋을 만든다(실제 시연이 아니다).

팔로워 1번 관절 축 간격 270 mm, 두 팔 모두 +Y를 본다. 매트 높이에서 손끝이 닿는 범위는
축 앞 약 110~390 mm(examples/towel_layout.py)라, 300 mm 깊이의 먼 변(잡는 점 = 변에서 15 mm 안)과
가까운 변을 한 자리에서 함께 잡을 수 없다. 그래서 수건을 먼저 끌어당긴 뒤 반 접는다.

  당기기(두 팔): 가까운 변을 잡아 잡는 점이 축 앞 112 mm, 수건 중심이 두 축 가운데에 오도록 끈다.
                 처음 자리가 흩어져 있어도 접기는 늘 같은 자리에서 시작한다.
  반 접기(두 팔): 먼 변(축 앞 약 382 mm)을 들어 가까운 변 위에 내려놓는다.  -> 300 x 150
  3단 접기(T2, 한 팔씩): 왼쪽 변을 폭의 2/3 안쪽으로, 이어서 오른쪽 변을 그 위로. -> 100 x 150

관절 값은 examples/towel_layout.py의 OMX 기구 모델(링크 길이, 관절 범위, 자기 베이스 충돌)로
프레임마다 푼 값이다. 그리퍼 기울기는 앞 프레임에 가장 가까운, 닿는 값을 고른다.
천은 물리 시뮬레이션이 아니라 잡힌 변이 손끝을 따라가는 도식이고, 카메라 그림도 도식이다.
실제 팔로 보내지 않는다.

    python make_towel300_dataset.py --root <출력 폴더> --episodes 60 --task T2
"""

from __future__ import annotations

import argparse
import math
import os
import shutil
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, 'examples'))
from omx_lerobot import ACTION_KEY, IMAGE_KEYS, STATE_KEY, TASKS, dual_feature_names  # noqa: E402
from towel_layout import J2, LINK2, L3, TIP, Layout, base_gap, ik, rot  # noqa: E402

FPS = 15
H, W = 240, 320
SPACING = 270.0
TOWEL = 300.0                     # 정사각형 한 변
GRASP = 15.0                      # 잡는 점: 변에서 안쪽으로
INSET = 30.0                      # 반 접기와 당기기의 잡는 점: 모서리에서 X로 안쪽
MAT = 5.0                         # 매트 위 손끝 높이(towel_layout.MAT_Z)
DRAG_TO = 112.0                   # 당긴 뒤 잡는 점의 Y
NEAR0 = (125.0, 155.0)            # 처음 놓인 가까운 변 Y의 범위
SHIFT_X = 20.0                    # 수건 중심 X의 흩뜨림 ±
BASES = {'left': (-SPACING / 2, 0.0), 'right': (SPACING / 2, 0.0)}
SIDE = {'left': 'L', 'right': 'R'}
HOME = {'left': (-135.0, 150.0, 120.0), 'right': (135.0, 150.0, 120.0)}
WAIT = {'left': (-190.0, 110.0, 140.0), 'right': (190.0, 110.0, 140.0)}   # 3단 접기 때 쉬는 팔: 바깥쪽 위
OPEN, CLOSED = 1.0, 0.0           # 팔로워 그리퍼: 열림 1.0, 천을 문 채 닫힘 약 0.0(완전히 닫힘 -0.1)
HALF = 0.5                        # 반만 열기: 끝까지 벌린 손가락이 베이스(반 접기는 자기, 3단 접기는 상대 팔)에 닿는 곳
PITCHES = list(range(0, 91))      # 그리퍼 아래 기울기 후보(°)
# 정책 명령 관문 limits(configs/dual_arm.example.yaml)에서 0.03 rad 안쪽
GATE = [(-1.5408, 1.5408), (-1.78, 1.57), (-1.49, 1.59), (-2.97, 2.97)]
VMAX, GVMAX = 0.7, 1.6
PITCH_W = 1e-4                    # 목표 기울기 1°의 무게(rad² 단위). 10° 차이 = 0.01
LAYOUT = Layout(SPACING, TOWEL, TOWEL, 100.0, INSET, GRASP, PITCHES)


class Unreachable(ValueError):
    pass


def solve(arm: str, x: float, y: float, z: float, pitch: float, prev: list[float] | None, grip: float = OPEN) -> list[float]:
    """손끝 (x, y, z) mm의 관절 값 1~5번(rad).

    기울기 후보와 팔꿈치 방향 가운데, 앞 프레임 관절 값과의 거리와 목표 기울기 pitch(°)와의 차이를
    더한 값이 가장 작은 풀이를 고른다. 목표 기울기가 구간 사이에서 매끈하게 바뀌어 손목이 튀지 않는다.
    자기 베이스 충돌은 그 프레임의 그리퍼 값(벌린 손가락)으로 본다."""
    f, l = LAYOUT.local(x, y, SIDE[arm])
    r, q1 = math.hypot(f, l) / 1000, math.atan2(l, f)
    cands = []
    for p in PITCHES:
        for q2, q3, q4 in ik(r, z / 1000, math.radians(p)):
            q = [q1, q2, q3, q4, 0.0]
            if all(lo <= v <= hi for v, (lo, hi) in zip(q, GATE)):
                d = 0.0 if prev is None else sum((a - b) ** 2 for a, b in zip(q, prev))
                cands.append((d + PITCH_W * (p - pitch) ** 2, q))
    for _, q in sorted(cands, key=lambda c: c[0]):
        if base_gap(q + [grip]) >= 0:
            return q
    raise Unreachable(f'{arm} 팔이 닿지 않는 점입니다: ({x:.0f}, {y:.0f}, {z:.0f})')


NEUTRAL = [0.0, 0.0, 0.0, 0.0, 0.0]   # 첫 프레임: 선 자세에 가까운 풀이(뒤로 젖힌 팔꿈치를 피한다)


def solve_frame(f: dict, prev: dict | None) -> dict:
    return {a: solve(a, *f[a][:3], f[a][4], NEUTRAL if prev is None else prev[a], f[a][3]) for a in ('left', 'right')}


def smooth(t: float) -> float:
    t = min(1.0, max(0.0, t))
    return t * t * (3 - 2 * t)


def keyframes(task: str, cx0: float, n0: float, cx: float, n1: float) -> list[tuple[float, dict, str]]:
    """(지속 초, 팔별 (x, y, z, 그리퍼, 목표 기울기°), 구간 이름).

    cx0, n0: 처음 수건 중심 X와 가까운 변 Y. cx, n1: 당긴 뒤(가운데로 끌어와 두 팔 사이에 맞춘 뒤)의 값.

    목표 기울기는 examples/towel_layout.py로 잰 닿는 범위 안에서 골랐다: 먼 변 잡기 0~32°,
    축 앞 112 mm 근처 85~90°, 그 밖은 넓다."""
    lx, rx = cx - TOWEL / 2, cx + TOWEL / 2
    gl, gr = lx + INSET, rx - INSET
    far = n1 + TOWEL
    home = {a: (*HOME[a], OPEN, 70.0) for a in HOME}
    k = [(0.6, home, 'start')]

    def both(yl, zl, g, p, dur, name, xl=gl, xr=gr):
        k.append((dur, {'left': (xl, yl, zl, g, p), 'right': (xr, yl, zl, g, p)}, name))

    wait = {a: (*WAIT[a], HALF, 70.0) for a in WAIT}

    def one(arm, x, y, z, g, p, dur, name):
        other = 'right' if arm == 'left' else 'left'
        k.append((dur, {arm: (x, y, z, g, p), other: wait[other]}, name))

    # 당기기
    gy, ox = n0 + GRASP, cx0 - TOWEL / 2 + INSET
    dl, dr = -TOWEL / 2 + INSET, TOWEL / 2 - INSET      # 당긴 뒤 잡는 점 X: 수건을 가운데로
    both(gy, 40, OPEN, 80, 1.8, 'drag_reach', ox, ox + TOWEL - 2 * INSET)
    both(gy, MAT, OPEN, 88, 0.7, 'drag_descend', ox, ox + TOWEL - 2 * INSET)
    both(gy, MAT, CLOSED, 88, 0.5, 'drag_grasp', ox, ox + TOWEL - 2 * INSET)
    both(DRAG_TO, MAT + 3, CLOSED, 88, 1.6, 'drag_pull', dl, dr)
    both(DRAG_TO, MAT + 3, OPEN, 88, 0.5, 'drag_release', dl, dr)
    both(DRAG_TO + 20, 45, OPEN, 75, 0.7, 'drag_retreat', dl, dr)
    # 반 접기
    fy, ry = far - GRASP, max(n1 + GRASP, DRAG_TO + 1)    # 축 앞 111 mm보다 가까우면 반 벌린 그리퍼가 닿지 않는다
    both(fy, 45, OPEN, 35, 1.8, 'fold1_reach')
    both(fy, MAT, OPEN, 22, 0.7, 'fold1_descend')
    both(fy, MAT, CLOSED, 22, 0.5, 'fold1_grasp')
    both((fy + ry) / 2, 0.33 * (fy - ry), CLOSED, 55, 1.4, 'fold1_carry')
    both(ry, MAT + 9, CLOSED, 88, 1.3, 'fold1_lay')
    both(ry, MAT + 9, HALF, 88, 0.5, 'fold1_release')     # 축 가까이라 끝까지 벌리면 자기 베이스에 닿는다
    both(ry + 25, 50, OPEN, 75, 0.7, 'fold1_retreat')
    if task == 'T2':
        y = n1 + TOWEL / 4                 # 반 접힌 띠의 가운데 줄
        third = TOWEL / 3
        k.append((1.0, {'left': home['left'], 'right': wait['right']}, 'wait'))
        for arm, sgn, edge, top in (('left', 1, lx, 10), ('right', -1, rx, 18)):
            g0, g1 = edge + sgn * GRASP, edge + sgn * (2 * third - GRASP)
            one(arm, g0, y, 40, HALF, 70, 1.4, f'{arm}_reach')
            one(arm, g0, y, MAT, HALF, 70, 0.6, f'{arm}_descend')
            one(arm, g0, y, MAT, CLOSED, 70, 0.5, f'{arm}_grasp')
            one(arm, edge + sgn * third, y, 60 + top, CLOSED, 60, 1.0, f'{arm}_carry')
            one(arm, g1, y, MAT + top, CLOSED, 60, 1.0, f'{arm}_lay')
            one(arm, g1, y, MAT + top, HALF, 60, 0.5, f'{arm}_release')
            if arm == 'left':
                k.append((1.2, {'left': wait['left'], 'right': wait['right']}, 'left_wait'))
    k.append((1.5, home, 'home'))
    return k


def rollout(task: str, rng: np.random.Generator):
    """프레임마다 팔별 손끝 (x, y, z, 그리퍼), 관절 값 [T, 12], 구간 이름, 수건 자리.

    구간마다 관절이 가장 많이 도는 양으로 지속 시간을 늘려, 매끈한 보간의 최고 속도가 관절 VMAX,
    그리퍼 GVMAX(rad/s)를 넘지 않게 한다(정책 명령 관문 max_step: 관절 1 rad/s, 그리퍼 2 rad/s)."""
    cx0 = float(rng.uniform(-SHIFT_X, SHIFT_X))
    n0 = float(rng.uniform(*NEAR0))
    cx = float(rng.uniform(-3, 3))                     # 끌 때 천이 조금 미끄러진다
    n1 = DRAG_TO - GRASP + float(rng.uniform(-3, 3))
    ks = keyframes(task, cx0, n0, cx, n1)
    frames, names, rows = [], [], []
    prev = ks[0][1]
    q = solve_frame(prev, None)
    for dur, target, name in ks:
        probe, qp, tv = None, q, {a: np.zeros(5) for a in q}
        for s in np.linspace(0, 1, 25)[1:]:
            probe = {a: tuple(p + (t - p) * s for p, t in zip(prev[a], target[a])) for a in prev}
            qn = solve_frame(probe, qp)
            for a in q:
                tv[a] += np.abs(np.subtract(qn[a], qp[a]))
            qp = qn
        need = max(max(float(tv[a].max()) for a in tv) * 1.5 / VMAX,
                   max(abs(target[a][3] - prev[a][3]) for a in prev) * 1.5 / GVMAX)
        dur = max(dur * rng.uniform(0.85, 1.2), need * rng.uniform(1.0, 1.15))
        n = max(1, round(dur * FPS))
        for i in range(1, n + 1):
            s = smooth(i / n)
            f = {a: tuple(p + (t - p) * s for p, t in zip(prev[a], target[a])) for a in prev}
            q = solve_frame(f, q)
            frames.append(f)
            names.append(name)
            rows.append(q['left'] + [f['left'][3]] + q['right'] + [f['right'][3]])
        prev = target
    return frames, np.array(rows, np.float32), names, {'cx0': cx0, 'n0': n0, 'cx': cx, 'n1': n1}


def _flip(moved: float) -> float:
    """잡은 변이 손끝 너머(+1)에서 손끝 안쪽(-1)으로 넘어가는 정도. 손끝이 40 mm 옮겨지면 다 넘어간다."""
    return 1.0 - 2.0 * min(1.0, max(0.0, moved / 40.0))


class Towel:
    """도식 수건. 가까운 변 n, 반 접기 때 먼 변 e(접힌 자락 끝), 3단 접기 때 왼쪽·오른쪽 변."""

    def __init__(self, cx0: float, n0: float, cx: float, n1: float):
        self.cx0, self.cx1 = cx0, cx
        self.L0, self.R0 = cx0 - TOWEL / 2, cx0 + TOWEL / 2
        self.n0, self.n1 = n0, n1
        self.n = n0
        self.e = None                      # 반 접기 중이거나 뒤의 자락 끝 Y
        self.xl, self.xr = self.L0, self.R0
        self.held = {'left': None, 'right': None}
        self.air = {}                      # 들려 있는 변의 손끝 (y 또는 x, z)

    def step(self, tips: dict, name: str) -> None:
        self.air = {}
        for arm, (x, y, z, g, _) in tips.items():
            closed = g < 0.5
            if name.startswith('drag') and closed:
                self.held[arm] = 'near'
            elif name.startswith('fold1') and closed:
                self.held[arm] = 'far'
            elif name.startswith(arm) and closed:
                self.held[arm] = 'side'
            elif not closed:
                self.held[arm] = None
        hold = {a: h for a, h in self.held.items() if h}
        if any(h == 'near' for h in hold.values()):
            gy = np.mean([tips[a][1] for a in hold])
            g0, g1 = self.n0 + GRASP, DRAG_TO
            t = 0.0 if abs(g0 - g1) < 1e-6 else (g0 - gy) / (g0 - g1)
            t = min(1.0, max(0.0, t))
            self.n = self.n0 + (self.n1 - self.n0) * t
            c = self.cx0 + (self.cx1 - self.cx0) * t
            self.L0, self.R0 = c - TOWEL / 2, c + TOWEL / 2
            self.xl, self.xr = self.L0, self.R0
        if any(h == 'far' for h in hold.values()):
            ys = [tips[a][1] for a in hold]
            zs = [tips[a][2] for a in hold]
            gy = float(np.mean(ys))
            self.e = gy + GRASP * _flip(self.far0 - GRASP - gy)
            self.air['far'] = (gy, float(np.mean(zs)))
        if self.held['left'] == 'side':
            gx = tips['left'][0]
            self.xl = gx - GRASP * _flip(gx - self.L0 - GRASP)
            self.air['left'] = (gx, tips['left'][2])
        if self.held['right'] == 'side':
            gx = tips['right'][0]
            self.xr = gx + GRASP * _flip(self.R0 - GRASP - gx)
            self.air['right'] = (gx, tips['right'][2])

    @property
    def far0(self):
        return self.n + TOWEL

    def crease(self):
        """반 접기 접힌 선 Y. 접지 않았으면 먼 변."""
        if self.e is None:
            return self.far0
        return min(self.far0, (self.far0 + self.e) / 2)


# ---------- 그림 ----------

X0, Y0, SCALE = -320.0, -10.0, 0.5          # 위 카메라: x -320~320, y -10~470 mm, 0.5 px/mm
CLOTH = (225, 215, 190)
FLAP = (190, 172, 140)
SIDEFLAP = (165, 145, 112)
SIDEFLAP2 = (145, 125, 98)
ARM = {'left': (220, 70, 70), 'right': (70, 100, 225)}


def _px(x: float, y: float) -> tuple[int, int]:
    return int(round(H - 1 - (y - Y0) * SCALE)), int(round((x - X0) * SCALE))


def _rect(img, x0, x1, y0, y1, color):
    if x1 - x0 < 0.5 or y1 - y0 < 0.5:
        return
    r1, c0 = _px(x0, y1)
    r0, c1 = _px(x1, y0)
    img[max(r1, 0):max(r0, 0) + 1, max(c0, 0):max(c1, 0) + 1] = color


def _dot(img, r, c, rad, color):
    r0, r1 = max(int(r - rad), 0), min(int(r + rad) + 1, img.shape[0])
    c0, c1 = max(int(c - rad), 0), min(int(c + rad) + 1, img.shape[1])
    if r0 >= r1 or c0 >= c1:
        return
    rr, cc = np.ogrid[r0:r1, c0:c1]
    img[r0:r1, c0:c1][(rr - r) ** 2 + (cc - c) ** 2 <= rad * rad] = color


def _line(img, p, q, color, width=2):
    n = int(max(abs(q[0] - p[0]), abs(q[1] - p[1]))) + 1
    for t in np.linspace(0, 1, n):
        _dot(img, p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t, width, color)


def arm_points(arm: str, q) -> list[tuple[float, float, float]]:
    """2번 관절, 팔꿈치, 손목, 손끝의 작업대 좌표(mm)."""
    q1, q2, q3, q4 = (float(v) for v in q[:4])
    a2, a3, a4 = q2, q2 + q3, q2 + q3 + q4
    j2 = J2
    p3 = j2 + rot(a2, LINK2)
    p4 = p3 + rot(a3, np.array([L3, 0.0]))
    tip = p4 + rot(a4, np.array([TIP, 0.0]))
    bx, by = BASES[arm]
    out = []
    for r, z in (j2, p3, p4, tip):
        r, z = 1000 * r, 1000 * z
        out.append((bx - r * math.sin(q1), by + r * math.cos(q1), z))
    return out


def render_top(t: Towel, tips, q) -> np.ndarray:
    img = np.full((H, W, 3), (48, 52, 58), np.uint8)
    _rect(img, -300, 300, -10, 470, (62, 70, 66))                     # 매트
    c = t.crease()
    lo, hi = t.L0, t.R0
    # 3단 접기의 접힌 선
    cl = (t.L0 + t.xl) / 2 if t.xl > t.L0 + 1 else t.L0
    cr = (t.R0 + t.xr) / 2 if t.xr < t.R0 - 1 else t.R0
    _rect(img, max(lo, cl), min(hi, cr), t.n, c, CLOTH)
    if t.e is not None and t.e < t.far0 - 1:
        _rect(img, max(lo, cl), min(hi, cr), max(t.e, t.n), c, FLAP)
    if t.xl > t.L0 + 1:
        _rect(img, cl, t.xl, t.n, c, SIDEFLAP)
    if t.xr < t.R0 - 1:
        _rect(img, t.xr, cr, t.n, c, SIDEFLAP2)
    for arm in ('left', 'right'):
        pts = [_px(x, y) for x, y, _ in arm_points(arm, q[arm])]
        base = _px(*BASES[arm])
        _dot(img, base[0], base[1], 7, (120, 120, 130))
        chain = [base] + pts
        for a, b in zip(chain, chain[1:]):
            _line(img, a, b, ARM[arm], 2)
        x, y, z, g, _ = tips[arm]
        r, cc = pts[-1]
        _dot(img, r, cc, 3 + int(z / 25), ARM[arm])
        if g > 0.5:
            _dot(img, r, cc, 2, (255, 255, 255))
    return img


def render_side(t: Towel, tips, q) -> np.ndarray:
    """옆 카메라(+X 쪽에서 -X를 봄): 가로 = 작업대 Y, 세로 = 높이."""
    img = np.full((H, W, 3), (36, 38, 44), np.uint8)
    floor = H - 40
    img[floor:, :] = (62, 70, 66)

    def col(y):                                   # y -120~480 mm
        return int(round((y + 120) / 600 * W))

    def row(z):
        return int(round(floor - 1 - z * 0.6))

    c = t.crease()
    layers = 1 + (t.e is not None and t.e < t.far0 - 1) + (t.xl > t.L0 + 1) + (t.xr < t.R0 - 1)
    img[floor - 2 * layers:floor, col(t.n):col(c) + 1] = CLOTH
    if 'far' in t.air:
        y, z = t.air['far']
        _line(img, (row(2 * layers), col(c)), (row(z), col(y)), FLAP, 2)
    for arm in ('left', 'right'):
        pts = [(row(z), col(y)) for _, y, z in arm_points(arm, q[arm])]
        base = (row(0), col(BASES[arm][1]))
        chain = [base] + pts
        shade = ARM[arm] if arm == 'right' else tuple(int(v * 0.7) for v in ARM[arm])
        for a, b in zip(chain, chain[1:]):
            _line(img, a, b, shade, 2)
        _dot(img, pts[-1][0], pts[-1][1], 4, shade)
        if tips[arm][3] > 0.5:
            _dot(img, pts[-1][0], pts[-1][1], 2, (255, 255, 255))
    return img


def episode(task: str, rng: np.random.Generator):
    """(관절 값 [T,12], 프레임 손끝, 구간 이름, 수건 자리). 닿지 않으면 다시 뽑는다."""
    for _ in range(20):
        try:
            frames, cmds, names, info = rollout(task, rng)
            return cmds, frames, names, info
        except Unreachable:
            continue
    raise RuntimeError('닿는 에피소드를 20번 안에 뽑지 못했다')


def build(root: str, episodes: int, task: str, seed: int, overwrite: bool, preview: str | None) -> None:
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    if os.path.exists(root):
        if not overwrite:
            raise SystemExit(f'{root}가 이미 있습니다. --overwrite로 지우고 다시 만든다.')
        shutil.rmtree(root)
    names = dual_feature_names()
    features = {
        STATE_KEY: {'dtype': 'float32', 'shape': (len(names),), 'names': names},
        ACTION_KEY: {'dtype': 'float32', 'shape': (len(names),), 'names': names},
    }
    for key in IMAGE_KEYS.values():
        features[key] = {'dtype': 'video', 'shape': (H, W, 3), 'names': ['height', 'width', 'channels']}
    ds = LeRobotDataset.create(repo_id='local/omx_dual_towel300', fps=FPS, root=root, robot_type='omx_dual',
                               features=features, use_videos=True, image_writer_threads=4)
    rng = np.random.default_rng(seed)
    for ep in range(episodes):
        cmds, frames, seg, info = episode(task, rng)
        towel = Towel(info['cx0'], info['n0'], info['cx'], info['n1'])
        for i, tips in enumerate(frames):
            towel.step(tips, seg[i])
            # 팔로워는 리더 명령을 두 프레임 늦게 따라간다. 행동 = 다음 프레임의 리더 명령.
            state = cmds[max(0, i - 2)] + rng.normal(0, 0.002, 12).astype(np.float32)
            action = cmds[min(i + 1, len(cmds) - 1)]
            seen = {'left': state[:6], 'right': state[6:]}
            top, side = render_top(towel, tips, seen), render_side(towel, tips, seen)
            if preview and ep == 0 and i % 15 == 0:
                save_png(os.path.join(preview, f'ep0_{i:04d}_{seg[i]}.png'), np.concatenate([top, side], 1))
            ds.add_frame({STATE_KEY: state, ACTION_KEY: action,
                          IMAGE_KEYS['top']: top, IMAGE_KEYS['side']: side, 'task': TASKS[task]})
        ds.save_episode()
        print(f'에피소드 {ep + 1}/{episodes}: {len(frames)}프레임 ({len(frames) / FPS:.1f} s), '
              f'수건 (중심 X, 가까운 변) ({info["cx0"]:+.0f}, {info["n0"]:.0f}) -> ({info["cx"]:+.0f}, {info["n1"]:.0f}) mm', flush=True)
    ds.finalize()
    print(f'완료: {root}')


def save_png(path: str, img: np.ndarray) -> None:
    from PIL import Image
    os.makedirs(os.path.dirname(path), exist_ok=True)
    Image.fromarray(img).save(path)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--root', required=True, help='데이터셋을 만들 폴더(저장소 밖)')
    ap.add_argument('--episodes', type=int, default=60)
    ap.add_argument('--task', choices=sorted(TASKS), default='T2')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--overwrite', action='store_true')
    ap.add_argument('--preview', help='첫 에피소드의 1초마다 위·옆 그림을 PNG로 저장할 폴더')
    a = ap.parse_args(argv)
    build(a.root, a.episodes, a.task, a.seed, a.overwrite, a.preview)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
