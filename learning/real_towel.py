#!/usr/bin/env python3
"""실제 팔과 위 카메라로 수건을 접고, 그 실행을 omx_dual 학습 시연으로 기록한다.

리더 없이 켠 두 팔로워(./omx start --no-leader --guard)에 리더와 같은 길(/<arm>/leader/joint_trajectory
-> 바닥 충돌 방지 -> 충돌 방지 -> 팔로워)로 목표를 보낸다. 수건 자리는 위 카메라 영상에서 찾고,
영상 좌표는 calib3d로 맞춘 카메라 투영 행렬로 작업대 mm로 바꾼다.

  calib3d  한 팔씩 손목의 빨간 커넥터를 여러 점·두 높이에서 찍어 위 카메라 투영 P와 작업판 호모그래피를 맞춘다
  fit3d    저장한 보정 점으로 다시 맞춘다
  detect   지금 위 카메라 영상에서 수건을 찾아 크기와 자리(mm)를 보인다
  run      수건을 찾아 (당기기) -> 반 접기 -> 다시 보고 -> 반 접기 -> 시작 자세, 끝난 모습으로 성공을 판정한다.
           --record 면 15 fps로 관절 상태, 보낸 목표(행동), top·side JPEG를 에피소드 폴더에 남긴다
  grasp    한 팔로 한 점을 집어 들어 보고 그리퍼 값을 보인다(잡는 높이를 정할 때)
  start    시작 자세(두 팔을 수건 밖 바깥 위)로 옮긴다
  goto     충돌 방지 없이 켰을 때 두 팔 간격을 미리 재고 한 팔씩 주어진 자세로 옮긴다

로봇 컨테이너 안에서 PYTHONPATH=<저장소>/omx_collision_guard 로 실행한다.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
for p in (HERE, os.path.join(REPO, 'examples'), os.path.join(REPO, 'scripts'), os.path.join(REPO, 'omx_collision_guard')):
    if p not in sys.path:
        sys.path.insert(0, p)
import make_towel300_dataset as gen  # noqa: E402
from towel_layout import J2, L3, LINK2, TIP, rot  # noqa: E402

FPS = 15
RATE = 60                          # 목표를 보내는 주기(Hz). 15 fps 계획을 선형 보간한다
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
ARMS = ('left', 'right')
BASE_X = {'left': -135.0, 'right': 135.0}
GRASP = gen.GRASP
INSET = 30.0
DRAG_TO = gen.DRAG_TO
OPEN, HALF = gen.OPEN, gen.HALF
CLOSED = -0.10                     # 끝까지 조인다(기계적 닫힘 약 -0.106). 얇은 천은 -0.05로는 틈이 남는다
START = {'left': (-190.0, 110.0, 140.0), 'right': (190.0, 110.0, 140.0)}   # 수건 밖 바깥 위: 위 카메라가 수건을 다 본다
START_GRIP, START_PITCH = HALF, 70.0
JOINT_SPEED = 0.5                  # 관절 공간 이동(rad/s)
TRACK_RAD = 0.45                   # 팔 관절이 목표와 이만큼 넘게 0.6 s 벌어지면 멈춘다
STATE_STALE_S = 0.3
MAX_RATE = 0.95                    # 계획의 팔 관절 속도 한도(rad/s), 관문 max_step 1 rad/s 안쪽
ARM_COLS = [0, 1, 2, 3, 4, 6, 7, 8, 9, 10]
MID_RISE = 6.0                     # 가운데 잡기: 닫는 동안 올리는 높이 mm(z 7에서 닫힘을 유지한 값)
LAY_MIN = 120.0                    # 내려놓는 점의 가장 가까운 Y: 더 가까우면 반 벌린 그리퍼가 베이스에 닿는다
FOLD1_LIFT_X = 115.0               # 반 접기 1(가운데 들기)에서 두 팔이 잡는 X: 가운데에서 ±
FOLD2_FROM_NEAR_CREASE = 65.0      # 접힌 선이 가까운 쪽일 때: 더 가까우면 손가락이 오른팔 베이스(충돌 모델)에 닿는다
FOLD2_FROM_CREASE = 20.0           # 반 접기 2에서 잡는 점: 접힌 선(먼 변)에서 안쪽 mm


# ---------------------------------------------------------------- 기구

def fk(arm: str, q) -> tuple[float, float, float]:
    """관절 1~4번(rad)의 손끝 (x, y, z) mm. examples/towel_layout.ik 의 역."""
    a2, a3 = q[1], q[1] + q[2]
    a4 = a3 + q[3]
    tip = J2 + rot(a2, LINK2) + rot(a3, np.array([L3, 0.0])) + rot(a4, np.array([TIP, 0.0]))
    r, z = tip[0] * 1000, tip[1] * 1000
    f, l = r * math.cos(q[0]), r * math.sin(q[0])
    return BASE_X[arm] - l, f, z


def solve_pair(tips: dict, prev: dict | None) -> dict:
    """{arm: (x, y, z, 그리퍼, 기울기°)} -> {arm: 관절 1~5}."""
    out = {}
    for a, (x, y, z, g, p) in tips.items():
        out[a] = gen.solve(a, x, y, z, p, gen.NEUTRAL if prev is None else prev[a], g)
    return out


def plan_cart(keys: list[tuple[float, dict, str]], start: dict, q0: dict | None = None):
    """손끝 구간들을 15 fps 관절 계획으로. (계획 [T,12], 구간 이름 [T], 손끝 [T])

    start: 첫 손끝 {arm: (x,y,z,g,p)}. 구간 시간은 관절 0.7 rad/s, 그리퍼 1.6 rad/s를 넘지 않게 늘린다."""
    prev = start
    q = solve_pair(prev, q0)
    rows, names, tips = [], [], []
    for dur, target, name in keys:
        qp, tv = q, {a: np.zeros(5) for a in q}
        for s in np.linspace(0, 1, 25)[1:]:
            probe = {a: tuple(p + (t - p) * s for p, t in zip(prev[a], target[a])) for a in prev}
            qn = solve_pair(probe, qp)
            for a in q:
                tv[a] += np.abs(np.subtract(qn[a], qp[a]))
            qp = qn
        need = max(max(float(tv[a].max()) for a in tv) * 1.5 / gen.VMAX,
                   max(abs(target[a][3] - prev[a][3]) for a in prev) * 1.5 / gen.GVMAX)
        n = max(1, round(max(dur, need) * FPS))
        for _ in range(5):          # 풀이가 중간에 손목을 바꾸면 샘플 25개로는 놓친다: 실제 프레임으로 다시 잰다
            seg, segtips, qs = [], [], q
            last = np.array(q['left'] + [prev['left'][3]] + q['right'] + [prev['right'][3]])
            for i in range(1, n + 1):
                s = gen.smooth(i / n)
                f = {a: tuple(p + (t - p) * s for p, t in zip(prev[a], target[a])) for a in prev}
                qs = solve_pair(f, qs)
                seg.append(qs['left'] + [f['left'][3]] + qs['right'] + [f['right'][3]])
                segtips.append(f)
            rate = (np.abs(np.diff(np.vstack([last, seg]), axis=0))[:, ARM_COLS] * FPS).max()
            if rate <= MAX_RATE:
                break
            n = int(math.ceil(n * rate / (0.9 * MAX_RATE)))
        q = qs
        rows += seg
        names += [name] * len(seg)
        tips += segtips
        prev = target
    return np.array(rows, np.float64), names, tips


def plan_joint(q_from: np.ndarray, q_to: np.ndarray, speed: float = JOINT_SPEED) -> np.ndarray:
    """두 12관절 자세 사이 매끈한 관절 공간 계획(15 fps)."""
    d = np.abs(q_to - q_from)
    dur = max(1.0, float(max(d.max() * 1.5 / speed, 0)))
    n = max(2, round(dur * FPS))
    return np.array([q_from + (q_to - q_from) * gen.smooth(i / n) for i in range(1, n + 1)])


def start_q() -> np.ndarray:
    q = solve_pair({a: (*START[a], START_GRIP, START_PITCH) for a in ARMS}, None)
    return np.array(q['left'] + [START_GRIP] + q['right'] + [START_GRIP])


# ---------------------------------------------------------------- 영상

def cloth_mask(bgr: np.ndarray) -> np.ndarray:
    """수건(희거나 파란 무늬) 화소 마스크. 매트와 팔은 어둡다. 가장 큰 덩어리만 남기고 구멍을 메운다."""
    import cv2
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    s, v = hsv[..., 1].astype(int), hsv[..., 2].astype(int)
    m = ((v > 120) | ((s > 60) & (v > 80))).astype(np.uint8) * 255
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (25, 25)))   # 매단 고리·전선 같은 가는 돌기를 지운다
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k, iterations=2)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return np.zeros_like(m)
    big = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    out = (lab == big).astype(np.uint8) * 255
    cs, _ = cv2.findContours(out, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cv2.drawContours(out, cs, -1, 255, -1)
    return out


def to_mm(H: np.ndarray, px: np.ndarray) -> np.ndarray:
    px = np.asarray(px, np.float64).reshape(-1, 2)
    h = np.c_[px, np.ones(len(px))] @ H.T
    return h[:, :2] / h[:, 2:]


def to_px(H: np.ndarray, mm: np.ndarray) -> np.ndarray:
    return to_mm(np.linalg.inv(H), mm)


def cloth_geometry(bgr: np.ndarray, H: np.ndarray) -> dict | None:
    """수건 윤곽(mm), 넓이, 최소 외접 사각형(중심, 가로 X 폭, 세로 Y 깊이, 기울기°)."""
    import cv2
    m = cloth_mask(bgr)
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cs:
        return None
    c = max(cs, key=cv2.contourArea)
    if cv2.contourArea(c) < 2000:
        return None
    return geometry(to_mm(H, c.reshape(-1, 2)))


def geometry(pts) -> dict:
    """작업대 mm 윤곽 점들의 넓이, 최소 외접 사각형(중심, 가로 X 폭, 세로 Y 깊이, 기울기°), 끝 좌표."""
    import cv2
    pts = np.asarray(pts, np.float32)
    (cx, cy), (w, h), ang = cv2.minAreaRect(pts)
    if ang > 45:
        w, h, ang = h, w, ang - 90
    elif ang < -45:
        w, h, ang = h, w, ang + 90
    return {'outline': pts, 'area': float(cv2.contourArea(cv2.convexHull(pts))), 'center': (float(cx), float(cy)),
            'width': float(w), 'depth': float(h), 'angle': float(ang),
            'near': float(pts[:, 1].min()), 'far': float(pts[:, 1].max()),
            'left': float(pts[:, 0].min()), 'right': float(pts[:, 0].max())}


def after_fold1(g: dict) -> dict:
    """반 접기 뒤 모습(어림): 가운데 줄 너머를 가까운 쪽으로 뒤집는다. 계획 미리보기용."""
    pts = g['outline'].copy()
    mid = (g['near'] + g['far']) / 2
    pts[:, 1] = np.minimum(pts[:, 1], mid)
    return geometry(pts)


def shifted(g: dict, dx: float, dy: float) -> dict:
    return geometry(g['outline'] + np.array([dx, dy], np.float32))


def edge_y(outline: np.ndarray, x: float, which: str, band: float = 12.0) -> float | None:
    """윤곽에서 X가 x±band 안인 점들의 가장 가까운(near) 또는 먼(far) Y."""
    sel = outline[np.abs(outline[:, 0] - x) <= band]
    if len(sel) == 0:
        return None
    return float(sel[:, 1].min() if which == 'near' else sel[:, 1].max())


def judge(before: dict, after: dict | None, folds: int = 2) -> dict:
    """반 접기 folds번 성공: 반 접기 1번은 깊이 0.62배 이하·폭 0.8배 이상, 2번은 폭과 깊이 모두 0.62배 이하.
    윤곽 넓이가 외접 사각형의 0.75배 이상이어야 한다(구겨져 뭉친 것을 뺀다)."""
    if after is None:
        return {'success': False, 'reason': '수건이 보이지 않음'}
    rect = after['width'] * after['depth']
    fill = after['area'] / rect if rect > 0 else 0.0
    r_depth = after['depth'] / before['depth']
    r_width = after['width'] / before['width']
    if folds == 1:
        ok = r_depth <= 0.62 and r_width >= 0.8 and fill >= 0.75
    else:
        ok = r_depth <= 0.62 and r_width <= 0.62 and fill >= 0.75
    return {'success': bool(ok), 'depth_ratio': round(r_depth, 3), 'width_ratio': round(r_width, 3),
            'fill': round(fill, 3), 'width': round(after['width'], 1), 'depth': round(after['depth'], 1)}


# ---------------------------------------------------------------- 계획

def drag_keys(g: dict, z: float) -> tuple[list, dict]:
    """가까운 변을 두 팔로 잡아 잡는 점이 축 앞 DRAG_TO, 가운데에 오도록 끈다. (구간, 끝 손끝)"""
    out = g['outline']
    lx, rx = g['left'] + INSET, g['right'] - INSET
    yl, yr = edge_y(out, lx, 'near'), edge_y(out, rx, 'near')
    if yl is None or yr is None:
        raise ValueError('가까운 변을 찾지 못했습니다')
    half = math.hypot(rx - lx, (yr - yl)) / 2      # 잡은 두 점 사이 천 길이를 그대로 두고 가운데로
    dl, dr = -half, half
    k = []

    def both(xl, xr, yl_, yr_, zz, grip, p, dur, name):
        k.append((dur, {'left': (xl, yl_, zz, grip, p), 'right': (xr, yr_, zz, grip, p)}, name))

    both(lx, rx, yl + GRASP, yr + GRASP, 40, OPEN, 80, 1.8, 'drag_reach')
    both(lx, rx, yl + GRASP, yr + GRASP, z, OPEN, 88, 0.8, 'drag_descend')
    both(lx, rx, yl + GRASP, yr + GRASP, z, CLOSED, 88, 0.6, 'drag_grasp')
    both(dl, dr, DRAG_TO, DRAG_TO, z + 3, CLOSED, 88, 1.8, 'drag_pull')
    both(dl, dr, DRAG_TO, DRAG_TO, z + 3, HALF, 88, 0.5, 'drag_release')
    both(dl, dr, DRAG_TO + 20, DRAG_TO + 20, 45, HALF, 75, 0.7, 'drag_retreat')
    return k, k[-1][1]


def fold_keys(g: dict, z: float) -> list:
    """먼 변을 두 팔로 들어 가까운 변 위에 내려놓고 시작 자세로."""
    out = g['outline']
    lx, rx = g['left'] + INSET, g['right'] - INSET
    fl, fr = edge_y(out, lx, 'far'), edge_y(out, rx, 'far')
    nl, nr = edge_y(out, lx, 'near'), edge_y(out, rx, 'near')
    if None in (fl, fr):
        raise ValueError('먼 변을 찾지 못했습니다')
    # 가까운 변은 당긴 뒤 팔에 가려질 수 있다: 보이면 쓰고, 아니면 당긴 자리(DRAG_TO - GRASP)
    nl = DRAG_TO - GRASP if nl is None or nl < DRAG_TO - GRASP - 25 else nl
    nr = DRAG_TO - GRASP if nr is None or nr < DRAG_TO - GRASP - 25 else nr
    fyl, fyr = fl - GRASP, fr - GRASP
    ryl, ryr = max(nl + GRASP, DRAG_TO + 1), max(nr + GRASP, DRAG_TO + 1)
    k = []

    def both(yl, yr, zl, zr, grip, p, dur, name):
        k.append((dur, {'left': (lx, yl, zl, grip, p), 'right': (rx, yr, zr, grip, p)}, name))

    both(fyl, fyr, 45, 45, OPEN, 35, 1.8, 'fold1_reach')
    both(fyl, fyr, z, z, OPEN, 22, 0.8, 'fold1_descend')
    both(fyl, fyr, z, z, CLOSED, 22, 0.6, 'fold1_grasp')
    both((fyl + ryl) / 2, (fyr + ryr) / 2, 0.33 * (fyl - ryl), 0.33 * (fyr - ryr), CLOSED, 55, 1.6, 'fold1_carry')
    both(ryl, ryr, z + 9, z + 9, CLOSED, 88, 1.4, 'fold1_lay')
    both(ryl, ryr, z + 9, z + 9, HALF, 88, 0.5, 'fold1_release')
    both(ryl + 25, ryr + 25, 50, 50, HALF, 75, 0.7, 'fold1_retreat')
    return k


def fold1_lift_keys(g: dict, z: float) -> list:
    """두 팔이 수건의 가로 가운데 줄(앞뒤 가운데)을 잡아 들어 가까운 절반과 먼 절반이 늘어지게 한 뒤,
    내리면서 가까운 쪽으로 옮겨 두 절반을 포갠다. 접힌 선은 가까운 쪽, 두 변은 가운데 줄 자리에 남는다."""
    out = g['outline']
    cx = (g['left'] + g['right']) / 2
    gx = min(FOLD1_LIFT_X, (g['right'] - g['left']) / 2 - INSET)
    xs = {'left': cx - gx, 'right': cx + gx}
    y = {}
    for a, x in xs.items():
        n, f = edge_y(out, x, 'near'), edge_y(out, x, 'far')
        if n is None or f is None:
            raise ValueError('수건의 가까운 변이나 먼 변을 찾지 못했습니다')
        y[a] = (n, f)
    depth = float(np.mean([f - n for n, f in y.values()]))
    k = []

    def both(fy, zz, grip, p, dur, name):
        k.append((dur, {a: (xs[a], fy(*y[a]), zz, grip, p) for a in ARMS}, name))

    mid = lambda n, f: (n + f) / 2                                    # noqa: E731
    lay = lambda n, f: max(n + GRASP, LAY_MIN)                        # noqa: E731
    both(mid, 40, OPEN, 80, 1.6, 'fold1_reach')
    both(mid, z, OPEN, 88, 0.8, 'fold1_descend')
    both(mid, z + MID_RISE, CLOSED, 88, 1.5, 'fold1_grasp')         # 닫으면서 올려야 납작한 가운데를 집는다
    both(mid, depth / 2 + 40, CLOSED, 75, 2.4, 'fold1_lift')           # 두 절반이 매트에서 떨어질 때까지
    both(lambda n, f: mid(n, f) - 0.35 * depth / 2, 0.6 * depth / 2, CLOSED, 60, 1.8, 'fold1_lower')
    both(lay, z + 12, CLOSED, 70, 2.0, 'fold1_lay')
    both(lay, z + 12, HALF, 75, 0.6, 'fold1_release')
    both(lambda n, f: lay(n, f) + 25, 60, HALF, 75, 0.8, 'fold1_retreat')
    return k


def fold2_keys(g: dict, z: float, crease: str = 'far') -> list:
    """반 접힌 띠(가로로 긴)의 가운데를 왼팔로 잡아 들어 양쪽 절반이 늘어지게 한 뒤,
    내리면서 왼쪽으로 절반 폭만큼 옮겨 두 절반을 포개 놓는다. 잡는 점은 접힌 선(먼 변) 가까이라
    두 겹이 함께 들린다. 오른팔은 시작 자세(바깥 위)에서 기다린다."""
    cx = (g['left'] + g['right']) / 2
    half = min(g['width'], g['right'] - g['left']) / 2
    gy = edge_y(g['outline'], cx, crease)
    if gy is None:
        gy = g[crease]
    gy = gy - FOLD2_FROM_CREASE if crease == 'far' else gy + FOLD2_FROM_NEAR_CREASE
    park = (*START['right'], START_GRIP, START_PITCH)
    lay_x = cx - half + GRASP
    k = []

    def one(x, zz, grip, p, dur, name):
        k.append((dur, {'left': (x, gy, zz, grip, p), 'right': park}, name))

    one(cx, 40, OPEN, 80, 1.6, 'fold2_reach')
    one(cx, z, OPEN, 88, 0.8, 'fold2_descend')
    one(cx, z + MID_RISE, CLOSED, 88, 1.5, 'fold2_grasp')
    one(cx, half + 60, CLOSED, 75, 2.4, 'fold2_lift')          # 두 절반이 매트에서 떨어질 때까지
    one(cx - 0.35 * half, 0.6 * half, CLOSED, 60, 1.8, 'fold2_lower')   # 늘어진 끝이 매트에 닿는다
    one(lay_x, z + 12, CLOSED, 65, 2.0, 'fold2_lay')          # 끝은 제자리, 접힌 곳을 왼쪽으로 눕힌다
    one(lay_x, z + 12, HALF, 65, 0.6, 'fold2_release')
    one(lay_x + 20, 70, HALF, 70, 0.8, 'fold2_retreat')
    return k


def home_keys() -> list:
    return [(1.5, {a: (*START[a], START_GRIP, START_PITCH) for a in ARMS}, 'home')]


def need_drag(g: dict) -> bool:
    """가까운 변이 축 앞 75~130 mm, 가운데 ±30 mm, 기울기 ±8° 안이면 당기지 않고 바로 접는다."""
    out = g['outline']
    ys = [edge_y(out, g['left'] + INSET, 'near'), edge_y(out, g['right'] - INSET, 'near')]
    cx = (g['left'] + g['right']) / 2
    return not (all(y is not None and 75 <= y <= 130 for y in ys) and abs(cx) <= 30 and abs(g['angle']) <= 8)


def arm_gap(plan: np.ndarray) -> float:
    """계획 동안 두 팔 사이 최소 간격 mm(충돌 방지와 같은 캡슐 모델)."""
    from omx_collision_guard.distance import clearance
    lay = gen.LAYOUT
    q = np.asarray(plan)
    return min(clearance(lay.arms['L'], q[i:i + 1, :6], lay.arms['R'], q[i:i + 1, 6:])[0] for i in range(len(q))) * 1000


# ---------------------------------------------------------------- ROS

class Bot:  # pragma: no cover - needs ROS
    def __init__(self):
        import rclpy
        from sensor_msgs.msg import CompressedImage, JointState
        from std_msgs.msg import String
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('real_towel')
        self.JT, self.JTP, self.String = JointTrajectory, JointTrajectoryPoint, String
        self.q = {a: None for a in ARMS}
        self.qt = {a: 0.0 for a in ARMS}
        self.img = {}
        self.events = []
        for a in ARMS:
            self.node.create_subscription(JointState, f'/{a}/joint_states', lambda m, a=a: self.on_state(a, m), 20)
        for c in ('top', 'side'):
            self.node.create_subscription(CompressedImage, f'/{c}/image_raw/compressed',
                                          lambda m, c=c: self.img.__setitem__(c, (time.monotonic(), bytes(m.data))), 2)
        self.node.create_subscription(String, '/collision_guard/events',
                                      lambda m: self.events.append((time.monotonic(), m.data)), 20)
        self.out = {a: self.node.create_publisher(JointTrajectory, f'/{a}/leader/joint_trajectory', 10) for a in ARMS}
        self.active = self.node.create_publisher(String, '/omx_pose/active', 10)
        self.spin(1.0)

    def on_state(self, arm, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(j in idx for j in JOINTS):
            self.q[arm] = np.array([msg.position[idx[j]] for j in JOINTS])
            self.qt[arm] = time.monotonic()

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while True:
            self.rclpy.spin_once(self.node, timeout_sec=0.005)
            if time.monotonic() >= end:
                return

    def state12(self) -> np.ndarray:
        now = time.monotonic()
        for a in ARMS:
            if self.q[a] is None or now - self.qt[a] > STATE_STALE_S:
                raise RuntimeError(f'{a} 팔로워의 새 관절 상태가 없습니다')
        return np.r_[self.q['left'], self.q['right']]

    def image(self, cam: str, fresh_after: float | None = None, wait: float = 2.0):
        import cv2
        end = time.monotonic() + wait
        while time.monotonic() < end:
            got = self.img.get(cam)
            if got and (fresh_after is None or got[0] > fresh_after):
                return cv2.imdecode(np.frombuffer(got[1], np.uint8), cv2.IMREAD_COLOR)
            self.spin(0.02)
        raise RuntimeError(f'{cam} 영상이 없습니다')

    def send(self, q12):
        self.active.publish(self.String(data=json.dumps({'node': 'real_towel'})))
        for i, a in enumerate(ARMS):
            msg = self.JT(joint_names=list(JOINTS))
            msg.points = [self.JTP(positions=[float(v) for v in q12[6 * i:6 * i + 6]])]
            self.out[a].publish(msg)

    def hold(self):
        try:
            self.send(self.state12())
        except RuntimeError:
            pass

    def run(self, plan: np.ndarray, names: list[str] | None = None, rec=None) -> str | None:
        """계획을 RATE Hz로 보낸다. rec 가 있으면 FPS마다 (상태, 행동, 영상)을 남긴다. 실패 이유 또는 None."""
        self.spin(0.15)          # 계획을 세우는 동안 쌓인 상태를 받는다
        cur = self.state12()
        if np.abs(cur[[0, 1, 2, 3, 4, 6, 7, 8, 9, 10]] - plan[0][[0, 1, 2, 3, 4, 6, 7, 8, 9, 10]]).max() > 0.12:
            return '현재 자세가 계획의 첫 자세에서 0.12 rad 넘게 떨어져 있습니다'
        t0 = time.monotonic()
        ev0 = len(self.events)
        next_rec, far = 0, 0.0
        T = len(plan)
        while True:
            t = time.monotonic() - t0
            k = t * FPS
            i0 = min(int(k), T - 1)
            a = min(1.0, k - int(k)) if i0 < T - 1 else 0.0
            q = plan[i0] * (1 - a) + plan[min(i0 + 1, T - 1)] * a
            self.send(q)
            self.spin(0.0)
            try:
                st = self.state12()
            except RuntimeError as e:
                self.hold()
                return str(e)
            if rec is not None and next_rec <= i0 and next_rec < T:
                rec.add(st, plan[next_rec], self.img, names[next_rec] if names else '')
                next_rec += 1
            for _, text in self.events[ev0:]:
                try:
                    ev = json.loads(text)
                except ValueError:
                    continue
                if ev.get('kind') in ('hold', 'stop', 'reject'):
                    self.hold()
                    return f'충돌 방지 {ev.get("kind")}: {ev.get("reason")}'
            err = np.abs(st[[0, 1, 2, 3, 4, 6, 7, 8, 9, 10]] - q[[0, 1, 2, 3, 4, 6, 7, 8, 9, 10]]).max()
            far = far + 1 / RATE if err > TRACK_RAD else 0.0
            if far > 0.6:
                self.hold()
                return f'팔이 목표를 따라가지 못합니다({math.degrees(err):.0f}°)'
            if k >= T - 1 + 0.5 * FPS:     # 마지막 자세에서 0.5 s 더
                return None
            time.sleep(max(0.0, 1 / RATE - (time.monotonic() - t0 - t)))

    def goto(self, q12: np.ndarray, rec=None) -> str | None:
        self.spin(0.15)
        cur = self.state12()
        return self.run(plan_joint(cur, q12), ['start'] * 1000, rec)


class Recorder:
    """에피소드 폴더: top/000000.jpg, side/000000.jpg, data.npz(state, action, t, phase), info.json."""

    def __init__(self, root: str):
        self.root = root
        for c in ('top', 'side'):
            os.makedirs(os.path.join(root, c), exist_ok=True)
        self.state, self.action, self.t, self.phase, self.age = [], [], [], [], []
        self.t0 = time.monotonic()

    def add(self, state, action, imgs, phase):
        n = len(self.state)
        now = time.monotonic()
        for c in ('top', 'side'):
            ts, data = imgs[c]
            self.age.append(now - ts)
            with open(os.path.join(self.root, c, f'{n:06d}.jpg'), 'wb') as f:
                f.write(data)
        self.state.append(np.asarray(state, np.float32))
        self.action.append(np.asarray(action, np.float32))
        self.t.append(now - self.t0)
        self.phase.append(phase)

    def save(self, info: dict):
        np.savez(os.path.join(self.root, 'data.npz'), state=np.array(self.state), action=np.array(self.action),
                 t=np.array(self.t), phase=np.array(self.phase))
        info = dict(info, frames=len(self.state), fps=FPS,
                    max_image_age_s=float(max(self.age)) if self.age else None)
        with open(os.path.join(self.root, 'info.json'), 'w') as f:
            json.dump(info, f, ensure_ascii=False, indent=1)


# ---------------------------------------------------------------- 명령

CALIB_POINTS = {
    'left': [(-130, 140), (-130, 230), (-130, 320), (-90, 180), (-50, 140), (-50, 260), (-90, 360), (-20, 330)],
    'right': [(130, 140), (130, 230), (130, 320), (90, 180), (50, 140), (50, 260), (90, 360), (20, 330)],
}
# ---- 3D 보정: 손목 위 빨간 커넥터(위 카메라에서 늘 보인다)를 두 높이·두 기울기에서 찍어
#      카메라 투영 P(3x4)와 팔별 커넥터 위치(그리퍼 좌표 α, β, γ)를 함께 맞춘다.

CALIB3D_POSES = [(25.0, 70.0), (110.0, 25.0)]      # (손끝 높이 mm, 그리퍼 기울기°)


def red_pixel(bg, img):  # pragma: no cover - needs camera images
    """배경과 달라진 빨간 화소 덩어리(커넥터)의 중심."""
    import cv2
    d = cv2.absdiff(cv2.GaussianBlur(bg, (5, 5), 0), cv2.GaussianBlur(img, (5, 5), 0)).max(axis=2)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    h, s_, v = (hsv[..., i].astype(int) for i in range(3))
    m = ((((h < 8) | (h > 170)) & (s_ > 110) & (v > 70) & (d > 30))).astype(np.uint8) * 255
    n, lab, st, cen = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None
    i = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    if st[i, cv2.CC_STAT_AREA] < 4:
        return None
    return float(cen[i][0]), float(cen[i][1])


def marker_world(arm: str, q, off) -> np.ndarray:
    """관절 값과 그리퍼 좌표 오프셋(α 그리퍼 축, β 수직, γ 옆, m)의 커넥터 작업대 좌표(m)."""
    a2, a3 = q[1], q[1] + q[2]
    a4 = a3 + q[3]
    p4 = J2 + rot(a2, LINK2) + rot(a3, np.array([L3, 0.0]))
    rz = p4 + off[0] * rot(a4, np.array([1.0, 0.0])) + off[1] * rot(a4, np.array([0.0, 1.0]))
    c, s = math.cos(q[0]), math.sin(q[0])
    return np.array([BASE_X[arm] / 1000 - rz[0] * s + off[2] * c, rz[0] * c + off[2] * s, rz[1]])


def project(P, X):
    X = np.atleast_2d(X)
    h = np.c_[X, np.ones(len(X))] @ P.T
    return h[:, :2] / h[:, 2:]


def fit_camera(rows):
    """rows: [{'arm','q','px'}] -> (P, 팔별 오프셋, 화소 잔차). DLT로 시작해 LM으로 다듬는다."""
    arms = sorted({r['arm'] for r in rows})
    px = np.array([r['px'] for r in rows])

    def unpack(v):
        P = np.r_[v[:11], 1.0].reshape(3, 4)
        off = {a: v[11 + 3 * i:14 + 3 * i] for i, a in enumerate(arms)}
        return P, off

    def resid(v):
        P, off = unpack(v)
        X = np.array([marker_world(r['arm'], r['q'], off[r['arm']]) for r in rows])
        return (project(P, X) - px).ravel()

    X0 = np.array([marker_world(r['arm'], r['q'], np.zeros(3)) for r in rows])
    A = []
    for (X, Y, Z), (u, w) in zip(X0, px):
        A.append([X, Y, Z, 1, 0, 0, 0, 0, -u * X, -u * Y, -u * Z, -u])
        A.append([0, 0, 0, 0, X, Y, Z, 1, -w * X, -w * Y, -w * Z, -w])
    P0 = np.linalg.svd(np.array(A))[2][-1].reshape(3, 4)
    P0 = P0 / P0[2, 3]
    v = np.r_[P0.ravel()[:11], np.zeros(3 * len(arms))]
    lam = 1e-3
    r = resid(v)
    for _ in range(200):
        J = np.empty((len(r), len(v)))
        for k in range(len(v)):
            dv = np.zeros_like(v)
            dv[k] = 1e-6 * max(1.0, abs(v[k]))
            J[:, k] = (resid(v + dv) - resid(v - dv)) / (2 * dv[k])
        g = J.T @ r
        Hm = J.T @ J
        step = np.linalg.solve(Hm + lam * np.diag(np.diag(Hm) + 1e-12), -g)
        r2 = resid(v + step)
        if r2 @ r2 < r @ r:
            v, r, lam = v + step, r2, lam / 3
            if np.abs(step).max() < 1e-10:
                break
        else:
            lam *= 5
    P, off = unpack(v)
    return P, off, np.linalg.norm(r.reshape(-1, 2), axis=1)


def plane_h(P, z_mm: float = 1.0) -> np.ndarray:
    """화소 -> 작업대 mm 호모그래피(높이 z_mm 평면)."""
    M = np.c_[P[:, 0], P[:, 1], P[:, 2] * z_mm / 1000 + P[:, 3]]
    return np.diag([1000.0, 1000.0, 1.0]) @ np.linalg.inv(M)


def fit3d(calib_dir: str) -> str:  # pragma: no cover - needs files
    rows = [r for r in json.load(open(os.path.join(calib_dir, 'calib3d_points.json'))) if r['px'] is not None]
    P, off, res = fit_camera(rows)
    # 잔차가 큰 점(커넥터를 잘못 잡은 것)은 한 번 빼고 다시 맞춘다
    good = res < max(4.0, 3 * float(np.median(res)))
    if not good.all():
        rows = [r for r, g in zip(rows, good) if g]
        P, off, res = fit_camera(rows)
    H = plane_h(P)
    # 화소 잔차를 mm로: 그 점 근처 1화소가 몇 mm인지
    mm = []
    for r, e in zip(rows, res):
        a = to_mm(H, np.array([r['px'], [r['px'][0] + 1, r['px'][1]]]))
        mm.append(e * float(np.linalg.norm(a[1] - a[0])))
    with open(os.path.join(calib_dir, 'calib.json'), 'w') as f:
        json.dump({'H': H.tolist(), 'P': P.tolist(), 'offset_m': {a: o.tolist() for a, o in off.items()},
                   'residual_px': res.tolist(), 'points': len(rows)}, f, indent=1)
    offs = ', '.join(f'{a} ({o[0] * 1000:.0f}, {o[1] * 1000:.0f}, {o[2] * 1000:.0f}) mm' for a, o in off.items())
    return (f'3D 보정: {len(rows)}점, 화소 잔차 평균 {res.mean():.2f} 최대 {res.max():.2f}, '
            f'mm 환산 평균 {np.mean(mm):.1f} 최대 {np.max(mm):.1f}. 커넥터 오프셋 {offs}')


def cmd_calib3d(bot, a):  # pragma: no cover - needs ROS
    import cv2
    os.makedirs(a.out, exist_ok=True)
    sq = start_q()
    err = bot.goto(sq)
    if err:
        return err
    rows = []
    for arm in ARMS:
        if a.arm and arm != a.arm:
            continue
        tips = {x: (*START[x], START_GRIP, START_PITCH) for x in ARMS}
        qd = {x: list(sq[6 * i:6 * i + 5]) for i, x in enumerate(ARMS)}
        for j, (x, y) in enumerate(CALIB_POINTS[arm]):
            bot.spin(0.5)
            bg = bot.image('top', time.monotonic())
            cv2.imwrite(os.path.join(a.out, f'c3_{arm}_{j}_bg.jpg'), bg)
            keys = []
            for z, pitch in CALIB3D_POSES:
                keys.append((1.5, dict(tips, **{arm: (x, y, z, -0.05, pitch)}), f'p{z:.0f}'))
            try:
                plan_a, _, _ = plan_cart([(1.5, dict(tips, **{arm: (x, y, 60, -0.05, 70)}), 'above'), keys[0]], tips, qd)
                qa = {'left': list(plan_a[-1][0:5]), 'right': list(plan_a[-1][6:11])}
                plan_b, _, _ = plan_cart([keys[1]], keys[0][1], qa)
                qb = {'left': list(plan_b[-1][0:5]), 'right': list(plan_b[-1][6:11])}
                back, _, _ = plan_cart([(1.5, tips, 'start')], keys[1][1], qb)
            except gen.Unreachable as e:
                print(f'  {arm} {j}: {e}', flush=True)
                continue
            for k, plan in enumerate((plan_a, plan_b)):
                err = bot.run(plan)
                if err:
                    return err
                bot.spin(0.8)
                img = bot.image('top', time.monotonic())
                st = bot.state12()
                q = st[0:6] if arm == 'left' else st[6:12]
                p = red_pixel(bg, img)
                name = f'c3_{arm}_{j}_{k}.jpg'
                cv2.imwrite(os.path.join(a.out, name), img)
                tip = fk(arm, q)
                print(f'  {arm} {j}.{k}: 손끝 FK ({tip[0]:.0f}, {tip[1]:.0f}, {tip[2]:.0f}) 커넥터 화소 {p}', flush=True)
                rows.append({'arm': arm, 'q': [float(v) for v in q], 'px': p, 'file': name, 'tip': list(tip)})
            err = bot.run(back)
            if err:
                return err
            qd = {'left': list(back[-1][0:5]), 'right': list(back[-1][6:11])}
        err = bot.run(plan_joint(bot.state12(), sq))
        if err:
            return err
    with open(os.path.join(a.out, 'calib3d_points.json'), 'w') as f:
        json.dump(rows, f, indent=1)
    print(fit3d(a.out), flush=True)
    return None


def load_h(path):
    with open(path) as f:
        return np.array(json.load(f)['H'])


def overlay(bgr, H, g, path, extra=()):  # pragma: no cover - drawing
    import cv2
    img = bgr.copy()
    for x in range(-300, 301, 50):
        p = to_px(H, np.array([[x, 0], [x, 450]])).astype(int)
        cv2.line(img, tuple(p[0]), tuple(p[1]), (0, 255, 255) if x == 0 else (0, 120, 120), 1)
    for y in range(0, 451, 50):
        p = to_px(H, np.array([[-300, y], [300, y]])).astype(int)
        cv2.line(img, tuple(p[0]), tuple(p[1]), (0, 255, 255) if y == 0 else (0, 120, 120), 1)
    if g is not None:
        cv2.polylines(img, [to_px(H, g['outline']).astype(np.int32)], True, (0, 0, 255), 2)
    for (x, y), col in extra:
        p = to_px(H, np.array([[x, y]]))[0].astype(int)
        cv2.circle(img, tuple(p), 5, col, -1)
    cv2.imwrite(path, img)


def describe(g):
    return (f"폭 {g['width']:.0f} 깊이 {g['depth']:.0f} mm, 중심 ({g['center'][0]:+.0f}, {g['center'][1]:.0f}), "
            f"기울기 {g['angle']:+.1f}°, X {g['left']:+.0f}~{g['right']:+.0f}, Y {g['near']:.0f}~{g['far']:.0f}")


def cmd_detect(bot, a):  # pragma: no cover - needs ROS
    H = load_h(a.calib)
    img = bot.image('top', time.monotonic())
    g = cloth_geometry(img, H)
    os.makedirs(a.out, exist_ok=True)
    overlay(img, H, g, os.path.join(a.out, 'detect.jpg'))
    print('수건 없음' if g is None else describe(g), flush=True)
    return None


def cmd_run(bot, a):  # pragma: no cover - needs ROS
    """수건을 보고 (당기기) -> 반 접기 -> 다시 보고 -> 반 접기 -> 시작 자세. 단계마다 위 카메라로 다시 찾는다."""
    import cv2
    H = load_h(a.calib)
    sq = start_q()
    os.makedirs(a.out, exist_ok=True)
    if not a.dry and np.abs(bot.state12() - sq)[[0, 1, 2, 3, 4, 6, 7, 8, 9, 10]].max() > 0.05:
        err = bot.goto(sq)
        if err:
            return err
    bot.spin(0.5)
    img0 = bot.image('top', time.monotonic())
    g0 = cloth_geometry(img0, H)
    if g0 is None:
        return '수건을 찾지 못했습니다'
    print('처음 수건:', describe(g0), flush=True)
    rec, ep = None, None
    if a.record and not a.dry:
        os.makedirs(a.record, exist_ok=True)
        n = len([d for d in os.listdir(a.record) if d.startswith('ep_')])
        ep = os.path.join(a.record, f'ep_{n:04d}')
        rec = Recorder(ep)
        cv2.imwrite(os.path.join(a.out, 'run_before.jpg'), img0)
    info = {'before': {k: v for k, v in g0.items() if k != 'outline'}, 'z': a.z, 'phases': []}
    cur = {'tips': {x: (*START[x], START_GRIP, START_PITCH) for x in ARMS},
           'q': {'left': list(sq[0:5]), 'right': list(sq[6:11])}}

    def phase(keys, name):
        try:
            plan, names, _ = plan_cart(keys, cur['tips'], cur['q'])
        except gen.Unreachable as e:
            return f'{name} 계획 실패: {e}'
        gap = arm_gap(plan)
        print(f'[{name}] {len(plan) / FPS:.1f} s, 두 팔 최소 간격 {gap:.0f} mm', flush=True)
        for dur, t, nm in keys:
            if a.dry or a.verbose:
                print(f'    {nm}: ' + ', '.join(f"{x} ({v[0]:+.0f}, {v[1]:.0f}, {v[2]:.0f}) g {v[3]:.2f} p {v[4]:.0f}"
                                               for x, v in t.items()), flush=True)
        if gap < 25:
            return f'{name}: 두 팔 간격 {gap:.0f} mm < 25 mm'
        if not a.dry:
            err = bot.run(plan, names, rec)
            if err:
                return f'{name} 중 멈춤: {err}'
        cur['tips'] = keys[-1][1]
        cur['q'] = {'left': list(plan[-1][0:5]), 'right': list(plan[-1][6:11])}
        info['phases'].append(name)
        return None

    def look(name, sim):
        if a.dry:
            return sim
        bot.spin(0.3)
        img = bot.image('top', time.monotonic())
        g = cloth_geometry(img, H)
        cv2.imwrite(os.path.join(a.out, f'run_{name}.jpg'), img)
        print(f'{name}:', '수건 없음' if g is None else describe(g), flush=True)
        return g

    def finish(err, g_end=None):
        if not a.dry and err:
            bot.hold()
        if rec is not None:
            info['error'] = err
            info['after'] = None if g_end is None else {k: v for k, v in g_end.items() if k != 'outline'}
            info['judge'] = judge(g0, g_end) if g_end is not None and not err else {'success': False, 'reason': err}
            rec.save(info)
            print('기록:', ep, len(rec.state), '프레임, 성공', info['judge'].get('success'), flush=True)
        return err

    if rec:
        hold = np.repeat(sq[None], int(0.5 * FPS), 0)
        err = bot.run(hold, ['start'] * len(hold), rec)
        if err:
            return finish(err)
    g = g0
    if a.start_from == 'fold2':
        err = phase(fold2_keys(g0, a.z, a.crease), 'fold2') or phase(home_keys(), 'home')
        if err:
            return finish(err)
        g2 = look('end', None)
        if a.dry:
            return None
        print('반 접기 2 판정:', json.dumps(judge({'width': 2 * g0['width'], 'depth': 2 * g0['depth']}, g2),
                                          ensure_ascii=False), flush=True)
        return finish(None, g2)
    def fold1_ok(gg):
        try:
            keys = fold1_lift_keys(gg, a.z) if a.fold1 == 'lift' else fold_keys(gg, a.z)
            plan_cart(keys, cur['tips'], cur['q'])
            return True
        except (ValueError, gen.Unreachable):
            return False

    if a.force_drag or (need_drag(g0) if a.fold1 == 'edge' else not fold1_ok(g0)):
        try:
            dk, _ = drag_keys(g0, a.z)
        except ValueError as e:
            return finish(f'당기기 계획 실패: {e}')
        err = phase(dk, 'drag')
        if err:
            return finish(err)
        mean = lambda i: np.mean([dk[3][1][x][i] - dk[0][1][x][i] for x in ARMS])   # noqa: E731
        g = look('after_drag', shifted(g0, mean(0), mean(1)))
        if g is None:
            return finish('당긴 뒤 수건을 찾지 못했습니다')
    else:
        print('당기기 생략: 이미 접을 자리에 있습니다', flush=True)
    try:
        fk1 = fold1_lift_keys(g, a.z) if a.fold1 == 'lift' else fold_keys(g, a.z)
    except ValueError as e:
        return finish(f'반 접기 계획 실패: {e}')
    err = phase(fk1 + home_keys(), 'fold1')      # 시작 자세로 비켜서 팔이 띠를 가리지 않게 한 뒤 본다
    if err:
        return finish(err)
    g1 = look('after_fold1', after_fold1(g))
    j1 = judge(g0, g1, folds=1) if g1 is not None else {'success': False}
    print('반 접기 1 판정:', json.dumps(j1, ensure_ascii=False), flush=True)
    info['fold1'] = j1
    if a.stop_after == 'fold1' or not j1['success']:
        g_end = g1
        return finish(err or (None if a.stop_after == 'fold1' else '반 접기 1 실패'), g_end)
    err = phase(fold2_keys(g1, a.z, 'near' if a.fold1 == 'lift' else 'far'), 'fold2')
    if err:
        return finish(err)
    err = phase(home_keys(), 'home')
    if err:
        return finish(err)
    g2 = look('end', None)
    if a.dry:
        return None
    res = judge(g0, g2)
    print('최종 판정:', json.dumps(res, ensure_ascii=False), flush=True)
    return finish(None, g2)


def cmd_grasp(bot, a):  # pragma: no cover - needs ROS
    """한 팔 잡기 시험: 가까운 변을 잡고 30 mm 들어 그리퍼 값을 보고, 내려놓고 돌아온다."""
    H = load_h(a.calib)
    sq = start_q()
    err = bot.goto(sq)
    if err:
        return err
    bot.spin(0.5)
    g = cloth_geometry(bot.image('top', time.monotonic()), H)
    if g is None:
        return '수건을 찾지 못했습니다'
    arm = a.arm or 'left'
    if a.at:
        x, y = (float(v) for v in a.at.split(','))
    else:
        x = g['left'] + INSET if arm == 'left' else g['right'] - INSET
        y = edge_y(g['outline'], x, 'near') + a.grasp_in
    tips = {k: (*START[k], START_GRIP, START_PITCH) for k in ARMS}
    qd = {'left': list(sq[0:5]), 'right': list(sq[6:11])}
    P = a.pitch

    def at(z, grip, p=P):
        return dict(tips, **{arm: (x, y, z, grip, p)})
    import cv2
    os.makedirs(a.out, exist_ok=True)
    segs = [[(1.8, at(40, OPEN), 'reach'), (0.8, at(a.z, OPEN), 'descend')],
            [(a.close_s, at(a.z + a.close_rise, CLOSED), 'close')],
            [(0.6, at(a.z + a.close_rise + 5, CLOSED), 'rise5')],
            [(1.0, at(40, CLOSED), 'lift')]]
    print(f'{arm} 팔 ({x:.0f}, {y:.0f}) z {a.z} 기울기 {P}', flush=True)
    start, q = tips, qd
    for seg in segs:
        plan, names, _ = plan_cart(seg, start, q)
        err = bot.run(plan, names)
        if err:
            return err
        bot.spin(0.4)
        st = bot.state12()
        grip = st[5] if arm == 'left' else st[11]
        print(f'  {seg[-1][2]}: 그리퍼 {grip:+.3f}', flush=True)
        if seg[-1][2] in ('close', 'lift'):
            for cam in ('side', 'top'):
                cv2.imwrite(os.path.join(a.out, f'grasp_{arm}_{seg[-1][2]}_{cam}.jpg'),
                            bot.image(cam, time.monotonic()))
        start, q = seg[-1][1], {'left': list(plan[-1][0:5]), 'right': list(plan[-1][6:11])}
    q1 = q
    back, _, _ = plan_cart([(1.0, at(a.z + a.close_rise + 5, CLOSED), 'down'), (0.5, at(a.z + 5, OPEN), 'open'),
                            (1.0, at(40, OPEN), 'up'), (1.5, tips, 'start')], at(40, CLOSED), q1)
    return bot.run(back)


def cmd_goto(bot, a):  # pragma: no cover - needs ROS
    """충돌 방지 없이 켰을 때(./omx pose 불가) 두 팔을 주어진 자세(도 또는 poses.yaml 이름)로 한 팔씩 옮긴다.
    두 순서(오른팔 먼저, 왼팔 먼저)의 계획에서 두 팔 간격을 미리 재고, 25 mm 넘는 순서로만 움직인다."""
    if a.pose:
        from dual_arm import get_pose, load_poses
        poses = load_poses(a.poses_file, require_standard=False)
        td = get_pose(poses, a.pose, radians=True)
        target = np.array(td['left'] + td['right'], dtype=np.float64)
    else:
        if not a.left or not a.right:
            return '--pose 또는 --left, --right 를 모두 적으세요'
        target = np.radians([float(v) for v in a.left.split(',')] + [float(v) for v in a.right.split(',')])
    if len(target) != 12:
        return '--left, --right 는 관절 1~5와 그리퍼 여섯 값(도)입니다'
    bot.spin(0.2)
    cur = bot.state12()
    best = None
    for first in ('right', 'left'):
        mid = cur.copy()
        sl = slice(6, 12) if first == 'right' else slice(0, 6)
        mid[sl] = target[sl]
        plans = [plan_joint(cur, mid, 0.4), plan_joint(mid, target, 0.4)]
        gap = min(arm_gap(np.vstack([cur[None], pl])) for pl in plans)
        print(f'{first} 먼저: 두 팔 최소 간격 {gap:.0f} mm', flush=True)
        if best is None or gap > best[0]:
            best = (gap, first, plans)
    if best[0] < 25:
        return f'두 순서 모두 두 팔 간격이 25 mm보다 좁습니다({best[0]:.0f} mm). 손으로 떼어 주세요'
    if a.dry:
        return None
    for pl in best[2]:
        err = bot.run(pl)
        if err:
            return err
    return None


def cmd_start(bot, a):  # pragma: no cover - needs ROS
    return bot.goto(start_q())


def main(argv=None) -> int:  # pragma: no cover - needs ROS
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('command', choices=('calib3d', 'fit3d', 'detect', 'run', 'start', 'grasp', 'goto'))
    ap.add_argument('--calib', default='/workspace/towel_real/calib3/calib.json')
    ap.add_argument('--out', default='/workspace/towel_real/out')
    ap.add_argument('--arm', choices=ARMS)
    ap.add_argument('--z', type=float, default=gen.MAT, help='잡을 때 손끝 높이 mm')
    ap.add_argument('--record', help='에피소드를 남길 폴더')
    ap.add_argument('--dry', action='store_true')
    ap.add_argument('--pitch', type=float, default=88.0, help='grasp: 그리퍼 기울기°')
    ap.add_argument('--grasp-in', type=float, default=GRASP, help='grasp: 변에서 안쪽 mm')
    ap.add_argument('--close-s', type=float, default=0.6, help='grasp: 닫는 시간 s')
    ap.add_argument('--lift-first', type=float, default=0.0, help='grasp: 닫은 뒤 먼저 올릴 mm')
    ap.add_argument('--at', help='grasp: 잡을 점 x,y mm(없으면 가까운 변)')
    ap.add_argument('--left', help='goto: 왼팔 관절 1~5, 그리퍼(도, 쉼표)')
    ap.add_argument('--right', help='goto: 오른팔 관절 1~5, 그리퍼(도, 쉼표)')
    ap.add_argument('--pose', help='goto: configs/poses.yaml 의 자세 이름')
    ap.add_argument('--poses-file', default=os.path.join(REPO, 'configs', 'poses.yaml'), help='goto: poses.yaml 경로')
    ap.add_argument('--close-rise', type=float, default=0.0, help='grasp: 닫는 동안 올릴 mm')
    ap.add_argument('--stop-after', choices=('fold1',))
    ap.add_argument('--force-drag', action='store_true')
    ap.add_argument('--fold1', choices=('lift', 'edge'), default='lift',
                    help='반 접기 1: lift = 두 팔이 가운데 줄을 들어 포갠다, edge = 먼 변을 가까운 변 위로')
    ap.add_argument('--crease', choices=('near', 'far'), default='near', help='--start-from fold2 때 접힌 선 쪽')
    ap.add_argument('--start-from', choices=('fold2',), help='이미 반 접힌 수건에서 두 번째 접기만')
    ap.add_argument('--verbose', action='store_true')
    a = ap.parse_args(argv)
    if a.command == 'fit3d':
        print(fit3d(a.out), flush=True)
        return 0
    bot = Bot()
    try:
        err = {'calib3d': cmd_calib3d, 'detect': cmd_detect, 'grasp': cmd_grasp, 'goto': cmd_goto, 'run': cmd_run, 'start': cmd_start}[a.command](bot, a)
    except KeyboardInterrupt:
        bot.hold()
        err = '중단'
    except Exception:
        bot.hold()
        raise
    if err:
        print('실패:', err, flush=True)
        return 1
    print('완료', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
