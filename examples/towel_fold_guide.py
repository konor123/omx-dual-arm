#!/usr/bin/env python3
"""Guide video and still images of the folding motion that PLAN.md 3.2-3.5 is calculated for.

Left: the work area from above, operator at the bottom. Right: the moving arm from the side,
in the plane joint 1 turns it into. The arms come from the kinematics of examples/towel_layout.py.
Arms drawn solid follow what the calculation fixes: where the towel lies, the grasp and release
points, the straight carry with a sine lift of 0.33 x the travel, one gripper pitch per fold and
the waiting pose. Arms drawn faint and dashed are examples: the start and end poses, the approach
and the retreat, which the task definition of step 2 settles. The cloth in the air is schematic.

Needs matplotlib and ffmpeg (pip install matplotlib imageio-ffmpeg).

    python3 examples/towel_fold_guide.py --out docs/fold_guide
    python3 examples/towel_fold_guide.py --width 439 --depth 233 --step 0.05 --out docs/fold_guide
"""
import argparse
import math
import os
import shutil

import numpy as np

from towel_layout import (MAT_Z, TIP, Layout, base_gap, pair_gap, pitch_list, wait_gaps)
from omx_collision_guard.model import frames

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from matplotlib.animation import FFMpegWriter  # noqa: E402
from matplotlib.patches import Arc, Polygon, Rectangle  # noqa: E402

FPS = 20
HOVER = 60.0
COLORS = {'L': '#2563eb', 'R': '#ea580c'}
NAMES = {'L': '왼팔', 'R': '오른팔'}
LAYER = {1: '#d5ece8', 2: '#a9d6ce', 4: '#6fb9ac', 6: '#3d9888'}
GREY = '#8a8a8a'


def korean_font():
    """A font with Hangul and the signs used here (minus, arrow, degree)."""
    for regular, bold in (('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc', '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'),
                          ('/usr/share/fonts/truetype/nanum/NanumGothic.ttf', '/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf')):
        if os.path.exists(regular):
            for path in (regular, bold):
                if os.path.exists(path):
                    font_manager.fontManager.addfont(path)
            plt.rcParams['font.family'] = font_manager.FontProperties(fname=regular).get_name()
            return
    raise SystemExit('no Korean font found (Noto Sans CJK or Nanum Gothic)')


def smooth(u):
    u = min(max(u, 0.0), 1.0)
    return u * u * (3 - 2 * u)


def fmt(v):
    return f'{v:.0f}'.replace('-', '−')


def span(ps):
    return f'{ps[0]:g}~{ps[-1]:g}°'


class Guide:

    def __init__(self, a):
        self.a = a
        self.lay = Layout(a.spacing, a.width, a.depth, a.near_y, a.inset, a.grasp, pitch_list(a.step))
        lay = self.lay
        self.W, self.D, self.yn = a.width, a.depth, a.near_y
        self.far = self.yn + self.D
        self.mid = self.yn + self.D / 2
        self.g1, self.r1 = lay.fold1()
        self.g2, self.r2 = lay.fold2()
        ok1, self.range1 = lay.path_pitches(self.g1, self.r1, 40, 'L')
        ok2, self.range2 = lay.path_pitches(self.g2, self.r2, 30, 'L')
        if not (ok1 and ok2 and self.range1 and self.range2):
            raise SystemExit('this towel cannot be folded with one gripper pitch per fold; see towel_size_limit.py')
        middle = (self.range1[0] + self.range1[-1]) / 2
        self.p1 = a.pitch1 if a.pitch1 is not None else min(self.range1, key=lambda p: (abs(p - middle), p))
        self.p2 = a.pitch2 if a.pitch2 is not None else (45 if 45 in self.range2 else self.range2[len(self.range2) // 2])
        for p, rng in ((self.p1, self.range1), (self.p2, self.range2)):
            if p not in rng:
                raise SystemExit(f'pitch {p:g} is outside {span(rng)}')
        self.lift1 = 0.33 * math.dist(self.g1, self.r1)
        self.lift2 = 0.33 * math.dist(self.g2, self.r2)
        self.gap1 = pair_gap(lay, self.g1, self.r1, 40)
        self.wait_gap = wait_gaps(lay, a.wait)[0][1]
        j1 = [lay.joint1(x, y, 'L') for x, y, _ in lay.path(self.g2, self.r2, 30)]
        self.j1 = (min(j1), max(j1))
        self.wait = {s: (sx * a.spacing / 2, a.wait[0], a.wait[1], 60.0) for s, sx in (('L', -1), ('R', 1))}
        self.frames = []
        self.marks = {}

    # kinematics ---------------------------------------------------------------------------
    def solve(self, side, x, y, z, p, exact):
        q = self.lay.q_at(x, y, z, p, side)
        if q is not None and base_gap(q) >= 0:
            return q, p
        if exact:
            raise SystemExit(f'{side} arm cannot hold pitch {p:g} at ({x:.0f}, {y:.0f}, {z:.0f})')
        for d in sorted(np.arange(-45, 45.5, 0.5), key=abs):
            q = self.lay.q_at(x, y, z, p + d, side)
            if q is not None and base_gap(q) >= 0:
                return q, p + d
        raise SystemExit(f'{side} arm cannot reach ({x:.0f}, {y:.0f}, {z:.0f})')

    def chain(self, side, q, target):
        f = frames(self.lay.arms[side].base_t, np.array([q]))[0]
        pts = [f[1][:3, 3] * 1000, f[2][:3, 3] * 1000, f[3][:3, 3] * 1000, f[4][:3, 3] * 1000]
        tip = (f[4][:3, 3] + f[4][:3, :3] @ np.array([TIP, 0.0, 0.0])) * 1000
        if np.linalg.norm(tip - np.asarray(target)) > 0.5:
            raise SystemExit(f'drawn fingertip {tip} is off the commanded point {target}')
        axis = np.array([self.lay.arms[side].base[0] * 1000, 0.0, 0.0])
        heading = f[4][:3, 0]
        return {'pts': [axis] + pts + [tip], 'heading': heading, 'opening': f[5][:3, 1]}

    # timeline -----------------------------------------------------------------------------
    def pose(self, side, x, y, z, p, grip, exact):
        q, p = self.solve(side, x, y, z, p, exact)
        return {'xyz': (x, y, z), 'p': p, 'grip': grip, 'arm': self.chain(side, q, (x, y, z)), 'exact': exact}

    def add(self, seconds, step, arms, towel, active, path=None, basis=True):
        n = max(1, round(seconds * FPS))
        for i in range(n):
            u = i / (n - 1) if n > 1 else 1.0
            state = {s: f(u) for s, f in arms.items()}
            self.frames.append({'step': step, 'arms': {s: self.pose(s, *v) for s, v in state.items()},
                                'towel': towel(u, state), 'active': active, 'path': path, 'basis': basis})

    @staticmethod
    def hold(v):
        return lambda u: v

    @staticmethod
    def move(a, b, grip, exact=False):
        def f(u):
            w = smooth(u)
            return (*[a[i] + (b[i] - a[i]) * w for i in range(4)], grip, exact)
        return f

    @staticmethod
    def carry(a, b, p, lift, grip=False):
        def f(u):
            w = smooth(u)
            return (a[0] + (b[0] - a[0]) * w, a[1] + (b[1] - a[1]) * w, MAT_Z + lift * math.sin(math.pi * w), p, grip, True)
        return f

    def build(self):
        W, D, yn, far, mid = self.W, self.D, self.yn, self.far, self.mid
        g, wait = self.a.grasp, self.wait
        wl, wr = (*wait['L'], True, False), (*wait['R'], True, False)
        flat = lambda u, s: ('flat', 1.0)  # noqa: E731
        self.add(1.5, 'place', {'L': self.hold(wl), 'R': self.hold(wr)}, lambda u, s: ('place', smooth(u)), None, basis=False)
        self.add(1.5, 'place', {'L': self.hold(wl), 'R': self.hold(wr)}, flat, None, basis=False)

        # fold 1: both arms
        gl, rl = self.g1, self.r1
        p1 = self.p1
        above = {'L': (gl[0], gl[1], HOVER, p1), 'R': (-gl[0], gl[1], HOVER, p1)}
        down = {'L': (gl[0], gl[1], MAT_Z, p1), 'R': (-gl[0], gl[1], MAT_Z, p1)}
        self.add(2.0, 'f1-reach', {s: self.move(wait[s], above[s], True) for s in 'LR'}, flat, 'L', basis=False)
        self.add(1.0, 'f1-reach', {s: self.move(above[s], down[s], True) for s in 'LR'}, flat, 'L', basis=False)
        self.add(1.2, 'f1-grasp', {s: self.hold((*down[s], False, True)) for s in 'LR'}, flat, 'L')

        def towel1(u, state):
            y = state['L'][1]
            s = (gl[1] - y) / (gl[1] - rl[1])
            edge = y + g * (1 - 2 * s)
            return ('f1', edge, (far + edge) / 2)
        self.add(4.0, 'f1-carry', {'L': self.carry(gl, rl, p1, self.lift1), 'R': self.carry((-gl[0], gl[1]), (-rl[0], rl[1]), p1, self.lift1)},
                 towel1, 'L', path='f1')
        half = lambda u, s: ('half',)  # noqa: E731
        endl = {'L': (rl[0], rl[1], MAT_Z, p1), 'R': (-rl[0], rl[1], MAT_Z, p1)}
        self.add(1.2, 'f1-release', {s: self.hold((*endl[s], True, True)) for s in 'LR'}, half, 'L', path='f1')
        upl = {s: (endl[s][0], endl[s][1], HOVER, p1) for s in 'LR'}
        self.add(1.0, 'f1-back', {s: self.move(endl[s], upl[s], True) for s in 'LR'}, half, 'L', basis=False)
        self.add(1.6, 'f1-back', {s: self.move(upl[s], wait[s], True) for s in 'LR'}, half, 'L', basis=False)

        # fold 2: left, then right
        for side, sx, before, after in (('L', 1, 'half', 'left'), ('R', -1, 'left', 'done')):
            other = 'R' if side == 'L' else 'L'
            ga = (sx * self.g2[0], self.g2[1])
            ra = (sx * self.r2[0], self.r2[1])
            p2 = self.p2
            ab, dn, en = (*ga, HOVER, p2), (*ga, MAT_Z, p2), (*ra, MAT_Z, p2)
            st = lambda u, s, b=before: (b,)  # noqa: E731
            wo = self.hold((*wait[other], True, True))
            key = 'f2' + side
            self.add(2.0, key + '-reach', {side: self.move(wait[side], ab, True), other: wo}, st, side, basis=False)
            self.add(1.0, key + '-reach', {side: self.move(ab, dn, True), other: wo}, st, side, basis=False)
            self.add(1.2, key + '-grasp', {side: self.hold((*dn, False, True)), other: wo}, st, side)

            def towel2(u, state, side=side, ga=ga, ra=ra, before=before):
                x = state[side][0]
                s = (x - ga[0]) / (ra[0] - ga[0])
                sign = 1 if side == 'L' else -1
                edge = x - sign * g * (1 - 2 * s)
                outer = -sign * W / 2
                return ('f2', side, before, edge, (outer + edge) / 2)
            self.add(4.0, key + '-carry', {side: self.carry(ga, ra, p2, self.lift2), other: wo}, towel2, side, path=key)
            st2 = lambda u, s, b=after: (b,)  # noqa: E731
            self.add(1.2, key + '-release', {side: self.hold((*en, True, True)), other: wo}, st2, side, path=key)
            up = (*ra, HOVER, p2)
            self.add(1.0, key + '-back', {side: self.move(en, up, True), other: wo}, st2, side, basis=False)
            self.add(1.6, key + '-back', {side: self.move(up, wait[side], True), other: wo}, st2, side, basis=False)
        self.add(4.0, 'done', {'L': self.hold(wl), 'R': self.hold(wr)}, lambda u, s: ('done',), None, basis=False)

    # text ---------------------------------------------------------------------------------
    def text(self, step):
        W, D, yn, far = self.W, self.D, self.yn, self.far
        g, ins = self.a.grasp, self.a.inset
        gl, rl, g2, r2 = self.g1, self.r1, self.g2, self.r2
        lay = self.lay
        wy, wz = self.a.wait
        f1 = [f'잡는 자리  왼팔 ({fmt(gl[0])}, {fmt(gl[1])}) · 오른팔 ({fmt(-gl[0])}, {fmt(gl[1])})',
              f'    먼 변의 양 끝, 모서리에서 {fmt(ins)} mm · 변에서 {fmt(g)} mm 안쪽',
              f'놓는 자리  ({fmt(gl[0])}, {fmt(rl[1])}), ({fmt(-gl[0])}, {fmt(rl[1])}) · 가까운 변에서 {fmt(g)} mm 안쪽',
              f'손이 옮기는 거리 {fmt(gl[1] - rl[1])} mm · 들어 올리는 높이 가장 높을 때 {fmt(self.lift1)} mm',
              f'그리퍼 각도 {self.p1:g}° 하나로 유지 (계산상 되는 범위 {span(self.range1)})',
              f'1번 관절 축에서 잡는 자리 {fmt(lay.reach(*gl, "L"))} mm → 놓는 자리 {fmt(lay.reach(*rl, "L"))} mm',
              f'두 팔 사이 간격 {fmt(self.gap1)} mm 이상']

        def f2(side):
            sx = 1 if side == 'L' else -1
            other = 'R' if side == 'L' else 'L'
            target = sx * W / 6
            return [f'잡는 자리  {NAMES[side]} ({fmt(sx * g2[0])}, {fmt(g2[1])})',
                    f'    반 접은 수건의 {"왼쪽" if side == "L" else "오른쪽"} 옆 변 가운데, 변에서 {fmt(g)} mm 안쪽',
                    f'놓는 자리  ({fmt(sx * r2[0])}, {fmt(r2[1])}) · 옆 변을 X {"+" if sx > 0 else "−"}{fmt(abs(target))} 목표선에 맞춘다',
                    f'손이 옮기는 거리 {fmt(r2[0] - g2[0])} mm · 들어 올리는 높이 가장 높을 때 {fmt(self.lift2)} mm',
                    f'그리퍼 각도 {self.p2:g}° 하나로 유지 (계산상 되는 범위 {span(self.range2)})',
                    f'1번 관절 {self.j1[0]:.0f}~{self.j1[1]:.0f}° · 축에서 {fmt(lay.reach(*g2, "L"))} mm → {fmt(lay.reach(*r2, "L"))} mm',
                    f'{NAMES[other]}은 손끝을 ({fmt(self.wait[other][0])}, {fmt(wy)}), 높이 {fmt(wz)}에 두고 기다린다 · 간격 {fmt(self.wait_gap)} mm']
        t = {
            'place': ('1. 수건 놓기', '두 모서리를 잡고 펼쳐 표시한 자리에 한 번에 내려놓는다. 내려놓은 뒤 다듬지 않는다.',
                      [f'수건 {fmt(W)} × {fmt(D)} mm, 긴 변이 X와 나란하게',
                       f'자리  X {fmt(-W / 2)}~{fmt(W / 2)}, Y {fmt(yn)}~{fmt(far)} (가까운 변이 Y {fmt(yn)})',
                       f'두 옆 변이 각 팔로워 베이스 바로 앞에 온다 (베이스 X ±{fmt(self.a.spacing / 2)})',
                       '네 모서리 자리를 매트에 표시해 둔다',
                       '좌표 원점: 두 팔로워의 1번 관절 축 사이 가운데',
                       'X: 조작자가 보기에 오른쪽, Y: 조작자에게서 먼 쪽 (mm)']),
            'f1-reach': ('2. 반 접기: 두 팔이 먼 변으로 간다', '두 팔이 함께, 거울처럼 같은 동작으로 먼 변의 양 끝 위로 가서 내려간다.', f1),
            'f1-grasp': ('2. 반 접기: 먼 변의 양 끝을 위에서 집는다', f'모서리에서 {fmt(ins)} mm, 변에서 {fmt(g)} mm 안쪽을 집는다.', f1),
            'f1-carry': ('3. 반 접기: 들어 올려 조작자 쪽으로 당긴다', f'그리퍼 각도를 {self.p1:g}°로 유지한 채 같은 높이로 들어 올려 곧게 당긴다.', f1),
            'f1-release': ('4. 반 접기: 가까운 변에 맞춰 내려놓는다', '두 손을 함께 펴서 놓는다. 먼 변이 가까운 변 위에 겹친다.', f1),
            'f1-back': ('4. 반 접기: 손을 펴고 물러난다', f'반 접은 수건 {fmt(W)} × {fmt(D / 2)} mm, 두 겹.', f1),
            'f2L-reach': ('5. 3단 접기 (왼쪽): 왼팔이 왼쪽 옆 변으로 간다', '오른팔은 자기 베이스 앞에서 기다린다.', f2('L')),
            'f2L-grasp': ('5. 3단 접기 (왼쪽): 왼쪽 옆 변 가운데를 집는다', '두 겹을 함께 위에서 집는다.', f2('L')),
            'f2L-carry': ('5. 3단 접기 (왼쪽): 오른쪽으로 옮긴다', f'그리퍼 각도를 {self.p2:g}°로 유지하고 1번 관절을 돌려 곧게 옮긴다.', f2('L')),
            'f2L-release': ('5. 3단 접기 (왼쪽): 목표선에 맞춰 놓는다', f'옆 변을 X +{fmt(W / 6)} 목표선에 맞춘다.', f2('L')),
            'f2L-back': ('5. 3단 접기 (왼쪽): 물러나 기다린다', '왼팔은 손끝을 자기 베이스 앞으로 당겨 기다린다.', f2('L')),
            'f2R-reach': ('6. 3단 접기 (오른쪽): 오른팔이 오른쪽 옆 변으로 간다', '왼팔은 자기 베이스 앞에서 기다린다.', f2('R')),
            'f2R-grasp': ('6. 3단 접기 (오른쪽): 오른쪽 옆 변 가운데를 집는다', '두 겹을 함께 위에서 집는다.', f2('R')),
            'f2R-carry': ('6. 3단 접기 (오른쪽): 왼쪽으로 옮겨 덮는다', f'그리퍼 각도를 {self.p2:g}°로 유지하고 1번 관절을 돌려 곧게 옮긴다.', f2('R')),
            'f2R-release': ('6. 3단 접기 (오른쪽): 목표선에 맞춰 놓는다', f'옆 변을 X −{fmt(W / 6)} 목표선에 맞춘다.', f2('R')),
            'f2R-back': ('6. 3단 접기 (오른쪽): 물러난다', '오른팔은 손끝을 자기 베이스 앞으로 당긴다.', f2('R')),
            'done': ('7. 다 갠 수건', f'{fmt(W / 3)} × {fmt(D / 2)} mm, 여섯 겹. 바깥 틀 안에 들고 안쪽 틀을 덮으면 모양은 통과다.',
                     [f'자리  X {fmt(-W / 6)}~{fmt(W / 6)}, Y {fmt(yn)}~{fmt(yn + D / 2)}',
                      f'바깥 틀 {fmt(W / 3 + 40)} × {fmt(D / 2 + 40)} mm, 안쪽 틀 {fmt(W / 3 - 40)} × {fmt(D / 2 - 40)} mm (사방 20 mm)',
                      '반 접기: 옮긴 변의 두 모서리가 맞출 변의 모서리에서 15 mm 안',
                      '3단 접기: 옮긴 옆 변이 목표선에서 15 mm 안',
                      '겹이 뒤집히거나 말려 올라간 곳이 없다']),
        }
        return t[step]

    # drawing ------------------------------------------------------------------------------
    def setup(self):
        fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
        top = fig.add_axes([0.02, 0.07, 0.50, 0.80])
        side = fig.add_axes([0.56, 0.47, 0.42, 0.37])
        info = fig.add_axes([0.56, 0.05, 0.42, 0.38])
        info.axis('off')
        return fig, top, side, info

    def rect(self, ax, x0, x1, y0, y1, layers, **kw):
        if x1 - x0 > 0.01 and y1 - y0 > 0.01:
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor=LAYER[layers], edgecolor='#2f7f73', lw=1.0, **kw))

    def towel(self, ax, st):
        W, yn, far, mid = self.W, self.yn, self.far, self.mid
        h, t = W / 2, W / 6
        kind = st[0]
        if kind == 'place':
            w = st[1]
            ax.add_patch(Rectangle((-h, yn), W, self.D, facecolor=LAYER[1], edgecolor='#2f7f73', lw=1.0, alpha=0.15 + 0.85 * w))
        elif kind == 'flat':
            self.rect(ax, -h, h, yn, far, 1)
        elif kind == 'f1':
            edge, fold = st[1], st[2]
            self.rect(ax, -h, h, yn, fold, 1)
            self.rect(ax, -h, h, min(edge, fold), fold, 2, alpha=0.9, hatch='///')
        elif kind == 'half':
            self.rect(ax, -h, h, yn, mid, 2)
        elif kind == 'left':
            self.rect(ax, -t, t, yn, mid, 4)
            self.rect(ax, t, h, yn, mid, 2)
        elif kind == 'done':
            self.rect(ax, -t, t, yn, mid, 6)
        elif kind == 'f2':
            _, side, before, edge, fold = st
            if side == 'L':
                self.rect(ax, fold, h, yn, mid, 2)
                self.rect(ax, fold, edge, yn, mid, 4, alpha=0.9, hatch='///')
            else:
                self.rect(ax, -t, min(t, fold), yn, mid, 4)
                self.rect(ax, t, fold, yn, mid, 2)
                self.rect(ax, edge, fold, yn, mid, 6 if edge < t else 4, alpha=0.9, hatch='///')

    def draw_top(self, ax, fr):
        ax.clear()
        W, D, yn, far, mid = self.W, self.D, self.yn, self.far, self.mid
        S = self.a.spacing
        mx, my = max(200.0, W / 2 + 50), (min(100.0, yn - 50), max(400.0, far + 50))
        ax.set_xlim(-mx - 70, mx + 70)
        ax.set_ylim(-95, my[1] + 25)
        ax.set_aspect('equal')
        ax.set_axisbelow(True)
        ax.set_xticks(range(-int(mx // 50) * 50, int(mx) + 1, 50))
        ax.set_yticks(range(0, int(my[1]) + 1, 50))
        ax.tick_params(labelsize=7, colors='#555555')
        ax.grid(color='#eeeeee', lw=0.6)
        ax.add_patch(Rectangle((-mx, my[0]), 2 * mx, my[1] - my[0], facecolor='#f3f1ec', edgecolor='#c9c4b8', lw=1))
        # corner marks of the towel spot
        for cx, cy in ((-W / 2, yn), (W / 2, yn), (-W / 2, far), (W / 2, far)):
            dx, dy = (14 if cx < 0 else -14), (14 if cy == yn else -14)
            ax.plot([cx, cx + dx], [cy, cy], color='#333333', lw=1.6)
            ax.plot([cx, cx], [cy, cy + dy], color='#333333', lw=1.6)
        self.towel(ax, fr['towel'])
        step = fr['step']
        # targets
        if step.startswith('f1'):
            ax.plot([-W / 2 - 25, W / 2 + 25], [yn, yn], color='#16a34a', lw=1.2, ls='--')
            ax.text(-W / 2 - 30, yn, '가까운 변\n먼 변을 여기에 맞춘다', fontsize=7.5, color='#16a34a', va='center', ha='right')
        if step.startswith('f2'):
            for x in (-W / 6, W / 6):
                ax.plot([x, x], [yn - 25, mid + 25], color='#16a34a', lw=1.2, ls='--')
            ax.text(W / 6, mid + 30, f'목표선 X ±{fmt(W / 6)}', fontsize=7.5, color='#16a34a', ha='center')
        if step == 'done':
            t = W / 6
            for d, ls in ((20, '--'), (-20, ':')):
                ax.add_patch(Rectangle((-t - d, yn - d), 2 * (t + d), D / 2 + 2 * d, fill=False, edgecolor='#16a34a', lw=1.3, ls=ls))
        # grasp/release points and carry path
        self.points(ax, fr)
        # bases and operator
        for side, sx in (('L', -1), ('R', 1)):
            ax.add_patch(Rectangle((sx * S / 2 - 30, -30), 60, 60, facecolor='#e5e7eb', edgecolor='#6b7280', lw=1))
            ax.plot(sx * S / 2, 0, marker='+', color='#374151', ms=8)
            ax.text(sx * S / 2, -42, f'{NAMES[side]} 팔로워\n({fmt(sx * S / 2)}, 0)', fontsize=7.5, ha='center', va='top', color='#374151')
        ax.text(0, -78, '조작자 쪽 (리더 두 대는 이 뒤에)', fontsize=8, ha='center', color='#6b7280')
        ox, oy = -mx - 55, my[1] - 45
        ax.annotate('', xy=(ox, oy + 45), xytext=(ox, oy), arrowprops=dict(arrowstyle='->', color='#6b7280'))
        ax.text(ox + 6, oy + 45, 'Y', fontsize=8, va='center', color='#6b7280')
        ax.annotate('', xy=(ox + 45, oy), xytext=(ox, oy), arrowprops=dict(arrowstyle='->', color='#6b7280'))
        ax.text(ox + 45, oy - 6, 'X', fontsize=8, ha='center', va='top', color='#6b7280')
        for side in 'LR':
            self.arm_top(ax, side, fr['arms'][side], self.faded(fr, side))
        ax.set_title('위에서 본 모습 (위 카메라와 같은 방향, mm)', fontsize=9, loc='left', color='#374151')

    def points(self, ax, fr):
        step = fr['step']
        W, yn = self.W, self.yn
        if step.startswith('f1'):
            pairs = [((self.g1[0], self.g1[1]), (self.r1[0], self.r1[1])), ((-self.g1[0], self.g1[1]), (-self.r1[0], self.r1[1]))]
        elif step.startswith('f2L'):
            pairs = [(self.g2, self.r2)]
        elif step.startswith('f2R'):
            pairs = [((-self.g2[0], self.g2[1]), (-self.r2[0], self.r2[1]))]
        else:
            pairs = []
        for (gx, gy), (rx, ry) in pairs:
            ax.annotate('', xy=(rx, ry), xytext=(gx, gy), arrowprops=dict(arrowstyle='->', color='#111827', lw=1.4))
            ax.plot(gx, gy, marker='x', color='#dc2626', ms=9, mew=2.2)
            ax.plot(rx, ry, marker='o', mfc='none', mec='#16a34a', ms=9, mew=2)
            out = -1 if gx < 0 else 1
            ax.text(gx + out * 12, gy, '잡기', fontsize=8, ha='left' if out > 0 else 'right', va='center', color='#dc2626', fontweight='bold')
            if step.startswith('f1'):
                ax.text(rx + out * 12, ry, '놓기', fontsize=8, ha='left' if out > 0 else 'right', va='center', color='#15803d', fontweight='bold')
            else:
                ax.text(rx, ry - 14, '놓기', fontsize=8, ha='center', va='top', color='#15803d', fontweight='bold')
        if step.startswith('f2'):
            other = 'R' if step.startswith('f2L') else 'L'
            x, y, z, _ = self.wait[other]
            sx = 1 if x > 0 else -1
            ax.text(x + sx * 22, y, f'기다림\n높이 {fmt(z)}', fontsize=7.5, ha='left' if sx > 0 else 'right', va='center', color=COLORS[other])

    @staticmethod
    def faded(fr, side):
        """Arms drawn faint: start and end poses, approach and retreat (examples, not the calculated basis)."""
        if fr['basis']:
            return False
        return fr['active'] is None or fr['step'].startswith('f1') or side == fr['active']

    def arm_top(self, ax, side, ps, faded):
        pts = np.array(ps['arm']['pts'])
        c = COLORS[side]
        k = 0.4 if faded else 1.0
        ax.plot(pts[1:, 0], pts[1:, 1], color=c, lw=7, solid_capstyle='round', alpha=0.35 * k)
        ax.plot(pts[1:, 0], pts[1:, 1], color=c, lw=2.2, solid_capstyle='round', alpha=k, ls='--' if faded else '-')
        ax.plot(pts[2:5, 0], pts[2:5, 1], 'o', color=c, ms=3.5, alpha=k)
        tip = pts[-1]
        h = ps['arm']['heading'][:2]
        h = h / (np.linalg.norm(h) or 1)
        o = np.array([-h[1], h[0]])
        w = 11 if ps['grip'] else 2.5
        for sgn in (-1, 1):
            a = tip[:2] - h * 26 + o * sgn * w
            b = tip[:2] + o * sgn * w
            ax.plot([a[0], b[0]], [a[1], b[1]], color=c, lw=2.4, solid_capstyle='round', alpha=k)
        ax.plot(*tip[:2], marker='o', ms=4, color='white', mec=c, mew=1.5, alpha=k)

    def draw_side(self, ax, fr):
        ax.clear()
        side = fr['active'] or 'L'
        ps = fr['arms'][side]
        pts = np.array(ps['arm']['pts'])
        axis = pts[0]
        heading = ps['arm']['heading']
        flat = np.array([heading[0], heading[1]])
        flat = flat / (np.linalg.norm(flat) or 1)

        def rz(p):
            return float(np.dot(np.asarray(p[:2]) - axis[:2], flat)), float(p[2])
        ax.set_xlim(-110, 430)
        ax.set_ylim(-45, 300)
        ax.set_aspect('equal')
        ax.set_axisbelow(True)
        ax.tick_params(labelsize=7, colors='#555555')
        ax.grid(color='#eeeeee', lw=0.6)
        ax.add_patch(Rectangle((-110, 0), 540, MAT_Z, facecolor='#d6d3cb', edgecolor='none'))
        ax.add_patch(Rectangle((-40, 0), 80, 34, facecolor='#e5e7eb', edgecolor='#6b7280', lw=1))
        ax.plot([0, 0], [0, 110], color='#9ca3af', lw=0.8, ls=':')
        step = fr['step']
        pathkey = 'f1' if step.startswith('f1') else ('f2L' if step.startswith('f2L') else ('f2R' if step.startswith('f2R') else None))
        if pathkey:
            if pathkey == 'f1':
                a, b, lift, p = self.g1, self.r1, self.lift1, self.p1
                a, b = (a, b) if side == 'L' else ((-a[0], a[1]), (-b[0], b[1]))
            else:
                sx = 1 if pathkey == 'f2L' else -1
                a, b, lift, p = (sx * self.g2[0], self.g2[1]), (sx * self.r2[0], self.r2[1]), self.lift2, self.p2
            rs, zs = [], []
            for u in np.linspace(0, 1, 60):
                x, y = a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u
                rs.append(math.hypot(x - axis[0], y - axis[1]))
                zs.append(MAT_Z + lift * math.sin(math.pi * u))
            ax.plot(rs, zs, color='#111827', lw=1.2, ls='--')
            ra, rb = rs[0], rs[-1]
            ax.plot(ra, MAT_Z, marker='x', color='#dc2626', ms=8, mew=2)
            ax.plot(rb, MAT_Z, marker='o', mfc='none', mec='#16a34a', ms=8, mew=2)
            far_first = ra > rb
            ax.text(ra + (6 if far_first else -6), -8, f'잡기 {fmt(ra)}', fontsize=8, color='#dc2626', ha='left' if far_first else 'right', va='top')
            ax.text(rb + (-6 if far_first else 6), -8, f'놓기 {fmt(rb)}', fontsize=8, color='#15803d', ha='right' if far_first else 'left', va='top')
            k = int(np.argmax(zs))
            ax.plot([rs[k], rs[k]], [MAT_Z, zs[k]], color='#9ca3af', lw=0.8, ls=':')
            if abs(ra - rb) > 120:
                ax.text(rs[k] + 4, MAT_Z + 0.45 * (zs[k] - MAT_Z), f'최고\n{fmt(lift)}', fontsize=7.5, ha='left', va='center', color='#111827')
            else:
                ax.text(max(ra, rb) + 14, MAT_Z + 0.6 * (zs[k] - MAT_Z), f'최고 {fmt(lift)}', fontsize=7.5, ha='left', va='center', color='#111827')
        chain = [rz(p) for p in pts[1:]]
        cr, cz = zip(*chain)
        c = COLORS[side]
        k = 0.4 if self.faded(fr, side) else 1.0
        ax.plot(cr, cz, color=c, lw=8, solid_capstyle='round', alpha=0.3 * k)
        ax.plot(cr, cz, color=c, lw=2.4, solid_capstyle='round', alpha=k, ls='--' if k < 1 else '-')
        ax.plot(cr[1:4], cz[1:4], 'o', color=c, ms=4, alpha=k)
        wr, wz = chain[3]
        p = ps['p']
        ax.plot([wr, wr + 80], [wz, wz], color='#6b7280', lw=0.9, ls=':')
        ax.add_patch(Arc((wr, wz), 90, 90, theta1=-p, theta2=0, color=c, lw=1.5))
        ax.text(wr + 50, wz + 6, f'그리퍼 {p:g}°' if ps['exact'] else f'그리퍼 {p:.0f}°', fontsize=9, color=c, ha='left', va='bottom', fontweight='bold')
        ax.set_title(f'{NAMES[side]} 옆모습 (1번 관절 축에서 잰 거리 · 높이, mm)', fontsize=9, loc='left', color='#374151')

    def draw_info(self, ax, fr):
        ax.clear()
        ax.axis('off')
        title, caption, lines = self.text(fr['step'])
        ax.text(0, 1.0, '\n'.join(lines), fontsize=9, va='top', ha='left', color='#111827', linespacing=1.6, transform=ax.transAxes)
        ax.text(0, 0.09, '× 잡는 자리   ○ 놓는 자리   빗금: 들려서 움직이는 자락   초록 점선: 맞출 선   좌표는 mm',
                fontsize=8, color='#4b5563', transform=ax.transAxes, va='bottom')
        if not fr['basis']:
            ax.text(0, 0.0, '흐린 점선으로 그린 팔: 시작·끝 자세와 가는 길·물러나는 길은 예시다. 2단계 과제 정의서에서 정한다.',
                    fontsize=8, color=GREY, transform=ax.transAxes, va='bottom')

    def draw(self, fig, top, side, info, fr, idx):
        self.draw_top(top, fr)
        self.draw_side(side, fr)
        self.draw_info(info, fr)
        title, caption, _ = self.text(fr['step'])
        for t in list(fig.texts):
            t.remove()
        fig.text(0.02, 0.955, title, fontsize=16, fontweight='bold', color='#111827', va='center')
        fig.text(0.02, 0.915, caption, fontsize=10.5, color='#374151', va='center')
        fig.text(0.98, 0.955, f'수건 {fmt(self.W)} × {fmt(self.D)} mm · 베이스 간격 {fmt(self.a.spacing)} mm · 가까운 변 Y {fmt(self.yn)}',
                 fontsize=8.5, color='#6b7280', ha='right', va='center')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--spacing', type=float, default=300.0, help='distance between the two joint-1 axes')
    parser.add_argument('--width', type=float, default=300.0, help='towel width along X')
    parser.add_argument('--depth', type=float, default=200.0, help='towel depth along Y')
    parser.add_argument('--near-y', type=float, default=150.0, help='Y of the towel edge nearest the bases')
    parser.add_argument('--inset', type=float, default=30.0, help='fold 1 grasp point inset from the corner along X')
    parser.add_argument('--grasp', type=float, default=15.0, help='grasp depth inside the edge')
    parser.add_argument('--wait', type=float, nargs=2, default=(150.0, 120.0), metavar=('Y', 'Z'),
                        help='fingertip of the waiting arm in front of its own base')
    parser.add_argument('--step', type=float, default=5.0, help='gripper pitch step in degrees (must divide 90)')
    parser.add_argument('--pitch1', type=float, help='gripper pitch held in fold 1 (default: middle of the range)')
    parser.add_argument('--pitch2', type=float, help='gripper pitch held in fold 2 (default: 45)')
    parser.add_argument('--out', default='fold_guide', help='output folder')
    parser.add_argument('--stills-only', action='store_true', help='write the still images only')
    a = parser.parse_args()

    korean_font()
    guide = Guide(a)
    guide.build()
    tag = f'{fmt(a.width)}x{fmt(a.depth)}'
    os.makedirs(os.path.join(a.out, tag), exist_ok=True)
    fig, top, side, info = guide.setup()

    stills = {fr['step']: i for i, fr in enumerate(guide.frames)}
    carry = [i for i, fr in enumerate(guide.frames) if fr['step'] == 'f1-carry']
    stills['f1-mid'] = max(carry, key=lambda i: guide.frames[i]['arms']['L']['xyz'][2])
    names = [('place', '01_place'), ('f1-grasp', '02_fold1_grasp'), ('f1-mid', '03_fold1_carry'),
             ('f1-release', '04_fold1_release'), ('f2L-grasp', '05_fold2_left_grasp'), ('f2L-release', '06_fold2_left_release'),
             ('f2R-grasp', '07_fold2_right_grasp'), ('f2R-release', '08_fold2_right_release'), ('done', '09_done')]
    written = []
    for key, name in names:
        if key in stills:
            guide.draw(fig, top, side, info, guide.frames[stills[key]], stills[key])
            path = os.path.join(a.out, tag, name + '.png')
            fig.savefig(path, dpi=100)
            written.append(path)
    print('\n'.join(written))

    if not a.stills_only:
        exe = shutil.which('ffmpeg')
        if exe is None:
            import imageio_ffmpeg
            exe = imageio_ffmpeg.get_ffmpeg_exe()
        plt.rcParams['animation.ffmpeg_path'] = exe
        path = os.path.join(a.out, f'towel_fold_{tag}.mp4')
        writer = FFMpegWriter(fps=FPS, codec='libx264', extra_args=['-pix_fmt', 'yuv420p', '-crf', '23'])
        with writer.saving(fig, path, dpi=100):
            for i, fr in enumerate(guide.frames):
                guide.draw(fig, top, side, info, fr, i)
                writer.grab_frame()
        print(f'{path} ({len(guide.frames) / FPS:.1f} s, {len(guide.frames)} frames)')


if __name__ == '__main__':
    main()
