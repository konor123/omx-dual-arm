#!/usr/bin/env python3
"""위 카메라 영상과 팔 관절 상태로 수건 반씩 두 번 접기 완료를 인식한다.

가림·중간 접기 오탐을 막기 위해 다음 조건이 hold_s 동안 이어질 때만 완료로 판정한다.
1. 시작 뒤 min_elapsed_s 이상 지남
2. 위 카메라 판정(judge_fold, 폭·깊이 <= 0.62배, 채움 >= 0.75) 통과
3. 수건 마스크가 한 덩어리 위주(dominance >= 0.85)이고 전체 밝은 면적이 시작의 0.42배 이하
4. 두 팔 손끝이 수건 영역 위를 가리지 않음(들려 있거나 시작/대기 자리이거나 수건 밖)
5. 수건 중심 이동량이 max_center_drift_mm 이내로 유지됨

    python3 scripts/fold_watch.py replay --dataset <LeRobot v3> --calib <calib.json>
    python3 scripts/fold_watch.py watch  --calib <calib.json> --panel http://127.0.0.1:7070
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import subprocess
import sys
import time
import urllib.error
import urllib.request
from collections.abc import Sequence
from typing import Any

import numpy as np

SCRIPTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(SCRIPTS)
if SCRIPTS not in sys.path:
    sys.path.insert(0, SCRIPTS)

from dual_arm import ARMS, order_arm_values  # noqa: E402

# OMX 기구 상수 (examples/towel_layout.py, learning/real_towel.py와 같다)
BASE_X: dict[str, float] = {'left': -135.0, 'right': 135.0}
_J2 = (0.0, 0.0975)
_LINK2 = (0.0415, 0.11315)
_L3 = 0.162
_TIP = 0.123


def _rot(a: float, vx: float, vy: float) -> tuple[float, float]:
    c, s = math.cos(a), math.sin(a)
    return c * vx + s * vy, -s * vx + c * vy


def tip_fk(arm: str, q: Sequence[float]) -> tuple[float, float, float]:
    """관절 1~4번(rad)으로 작업대 좌표계 손끝 (x, y, z) mm를 계산한다."""
    if arm not in BASE_X:
        raise ValueError(f'알 수 없는 팔 이름입니다: {arm!r}')
    if len(q) < 4:
        raise ValueError(f'관절 값이 4개 이상 필요합니다: {len(q)}')
    q0, q1, q2, q3 = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    a2 = q1
    a3 = a2 + q2
    a4 = a3 + q3
    r2, z2 = _rot(a2, _LINK2[0], _LINK2[1])
    r3, z3 = _rot(a3, _L3, 0.0)
    r4, z4 = _rot(a4, _TIP, 0.0)
    r = (_J2[0] + r2 + r3 + r4) * 1000.0
    z = (_J2[1] + z2 + z3 + z4) * 1000.0
    f = r * math.cos(q0)
    lat = r * math.sin(q0)
    return BASE_X[arm] - lat, f, z


def find_calib_file(explicit: str | None = None, repo: str | None = None) -> str | None:
    """실제 위 카메라 보정 파일(calib.json / calib3d.json) 경로를 찾는다."""
    home = os.path.expanduser('~')
    base_repo = repo or REPO
    candidates = [
        explicit,
        os.environ.get('OMX_TOWEL_CALIB'),
        os.path.join(base_repo, 'configs', 'calib.json'),
        os.path.join(home, 'open_manipulator', 'docker', 'workspace', 'towel_real', 'calib3', 'calib.json'),
        os.path.join(home, 'omx-data', 'sim_package', '2026-12-07', 'calib3d.json'),
    ]
    for path in candidates:
        if path and os.path.isfile(path):
            return path
    return None


def load_homography(path: str) -> np.ndarray:
    """보정 JSON 파일에서 3x3 화소->작업대 mm 호모그래피 H를 읽는다."""
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    H = np.asarray(data['H'], dtype=np.float64)
    if H.shape != (3, 3) or not np.isfinite(H).all():
        raise ValueError(f'유효한 3x3 호모그래피 H가 아닙니다: {path}')
    return H


def to_mm(H: np.ndarray, px: np.ndarray) -> np.ndarray:
    """화소 (N, 2)를 작업대 평면 mm (N, 2)로 투영한다."""
    pts = np.asarray(px, dtype=np.float64).reshape(-1, 2)
    h = np.c_[pts, np.ones(len(pts))] @ H.T
    return h[:, :2] / h[:, 2:]


def decode_jpeg(data: bytes) -> np.ndarray | None:
    """JPEG 바이트를 BGR OpenCV 영상으로 디코드한다."""
    import cv2

    arr = np.frombuffer(data, dtype=np.uint8)
    if arr.size == 0:
        return None
    return cv2.imdecode(arr, cv2.IMREAD_COLOR)


def geometry_from_mm(pts: Sequence[Sequence[float]] | np.ndarray) -> dict[str, Any]:
    """작업대 mm 윤곽 점들의 넓이, 최소 외접 사각형, 끝 좌표를 계산한다."""
    import cv2

    pts_f = np.asarray(pts, dtype=np.float32)
    (cx, cy), (w, h), ang = cv2.minAreaRect(pts_f)
    if ang > 45:
        w, h, ang = h, w, ang - 90
    elif ang < -45:
        w, h, ang = h, w, ang + 90
    return {
        'outline': pts_f,
        'area': float(cv2.contourArea(cv2.convexHull(pts_f))),
        'center': (float(cx), float(cy)),
        'width': float(w),
        'depth': float(h),
        'angle': float(ang),
        'near': float(pts_f[:, 1].min()),
        'far': float(pts_f[:, 1].max()),
        'left': float(pts_f[:, 0].min()),
        'right': float(pts_f[:, 0].max()),
    }


def cloth_analysis(bgr: np.ndarray, H: np.ndarray) -> dict[str, Any]:
    """위 카메라 BGR 영상에서 수건 기하와 마스크 분할(가림) 지표를 추출한다."""
    import cv2

    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    s, v = hsv[..., 1].astype(int), hsv[..., 2].astype(int)
    m = ((v > 120) | ((s > 60) & (v > 80))).astype(np.uint8) * 255
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (25, 25)))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k, iterations=2)

    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return {'geometry': None, 'largest_px': 0, 'total_px': 0, 'dominance': 0.0, 'components': 0}

    areas = [int(st[i, cv2.CC_STAT_AREA]) for i in range(1, n) if st[i, cv2.CC_STAT_AREA] >= 500]
    total_px = sum(areas)
    big_i = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    largest_px = int(st[big_i, cv2.CC_STAT_AREA])
    dominance = float(largest_px / total_px) if total_px > 0 else 0.0
    if largest_px < 2000:
        return {
            'geometry': None,
            'largest_px': largest_px,
            'total_px': total_px,
            'dominance': dominance,
            'components': len(areas),
        }

    out = (lab == big_i).astype(np.uint8) * 255
    cs, _ = cv2.findContours(out, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cv2.drawContours(out, cs, -1, 255, -1)
    cs2, _ = cv2.findContours(out, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cs2:
        return {
            'geometry': None,
            'largest_px': largest_px,
            'total_px': total_px,
            'dominance': dominance,
            'components': len(areas),
        }
    c = max(cs2, key=cv2.contourArea)
    if cv2.contourArea(c) < 2000:
        return {
            'geometry': None,
            'largest_px': largest_px,
            'total_px': total_px,
            'dominance': dominance,
            'components': len(areas),
        }
    geom = geometry_from_mm(to_mm(H, c.reshape(-1, 2)))
    return {
        'geometry': geom,
        'largest_px': largest_px,
        'total_px': total_px,
        'dominance': dominance,
        'components': len(areas),
    }


def judge_fold(before: dict[str, Any], after: dict[str, Any] | None, folds: int = 2) -> dict[str, Any]:
    """반 접기 folds번 성공 여부를 판정한다(learning/real_towel.judge와 같은 기준)."""
    if after is None:
        return {'success': False, 'reason': '수건이 보이지 않음'}
    rect = float(after['width']) * float(after['depth'])
    fill = float(after['area']) / rect if rect > 0 else 0.0
    r_depth = float(after['depth']) / float(before['depth'])
    r_width = float(after['width']) / float(before['width'])
    if folds == 1:
        ok = r_depth <= 0.62 and r_width >= 0.8 and fill >= 0.75
    else:
        ok = r_depth <= 0.62 and r_width <= 0.62 and fill >= 0.75
    return {
        'success': bool(ok),
        'depth_ratio': round(r_depth, 3),
        'width_ratio': round(r_width, 3),
        'fill': round(fill, 3),
        'width': round(float(after['width']), 1),
        'depth': round(float(after['depth']), 1),
    }


def tip_clear(
    tip: Sequence[float],
    geom: dict[str, Any],
    *,
    margin_xy: float = 5.0,
    clear_z: float = 95.0,
    park_y: float = 85.0,
) -> bool:
    """손끝이 수건 위를 가리지 않거나(높이·대기 자리) 작업 범위 바깥이면 True."""
    x, y, z = float(tip[0]), float(tip[1]), float(tip[2])
    if z >= clear_z or y <= park_y:
        return True
    return (
        x < float(geom['left']) - margin_xy
        or x > float(geom['right']) + margin_xy
        or y < float(geom['near']) - margin_xy
        or y > float(geom['far']) + margin_xy
    )


class CompletionWatcher:
    """시계열 위 카메라 판정·가림 제거·안정 지속 시간으로 작업 완료를 확정한다."""

    def __init__(
        self,
        *,
        folds: int = 2,
        min_elapsed_s: float = 8.0,
        hold_s: float = 1.3,
        max_center_drift_mm: float = 15.0,
        min_dominance: float = 0.85,
        max_total_area_ratio: float | None = None,
        margin_xy_mm: float = 5.0,
        clear_z_mm: float = 95.0,
        park_y_mm: float = 85.0,
    ) -> None:
        if folds not in (1, 2):
            raise ValueError(f'folds는 1 또는 2여야 합니다: {folds}')
        if min_elapsed_s < 0 or hold_s < 0 or max_center_drift_mm < 0:
            raise ValueError('시간·거리 기준은 0 이상이어야 합니다.')
        self.folds = folds
        self.min_elapsed_s = float(min_elapsed_s)
        self.hold_s = float(hold_s)
        self.max_center_drift_mm = float(max_center_drift_mm)
        self.min_dominance = float(min_dominance)
        self.max_total_area_ratio = (
            float(max_total_area_ratio)
            if max_total_area_ratio is not None
            else (0.42 if folds == 2 else 0.72)
        )
        self.margin_xy_mm = float(margin_xy_mm)
        self.clear_z_mm = float(clear_z_mm)
        self.park_y_mm = float(park_y_mm)

        self.before: dict[str, Any] | None = None
        self.initial_px: int | None = None
        self.started_at: float = 0.0
        self._streak: list[tuple[float, tuple[float, float]]] = []
        self.completed = False
        self.result: dict[str, Any] | None = None

    def set_initial(
        self,
        geom: dict[str, Any],
        total_px: int | None = None,
        started_at: float = 0.0,
    ) -> None:
        if not geom or float(geom.get('width', 0)) <= 0 or float(geom.get('depth', 0)) <= 0:
            raise ValueError('유효한 초기 수건 기하 정보가 필요합니다.')
        self.before = dict(geom)
        self.initial_px = int(total_px) if total_px and total_px > 0 else None
        self.started_at = float(started_at)
        self._streak.clear()
        self.completed = False
        self.result = None

    def _status(
        self,
        *,
        completed: bool,
        ready: bool,
        reason: str,
        elapsed_s: float,
        held_s: float,
        drift_mm: float | None,
        dominance: float,
        area_ratio: float | None,
        arms_clear: bool | None,
        judge: dict[str, Any] | None,
    ) -> dict[str, Any]:
        return {
            'completed': completed,
            'ready': ready,
            'reason': reason,
            'elapsed_s': round(float(elapsed_s), 2),
            'held_s': round(float(held_s), 2),
            'hold_s': round(self.hold_s, 2),
            'drift_mm': round(float(drift_mm), 1) if drift_mm is not None else None,
            'dominance': round(float(dominance), 3),
            'area_ratio': round(float(area_ratio), 3) if area_ratio is not None else None,
            'arms_clear': arms_clear,
            'judge': judge,
        }

    def update(
        self,
        now: float,
        geom: dict[str, Any] | None,
        *,
        total_px: int | None = None,
        dominance: float = 1.0,
        left_q: Sequence[float] | None = None,
        right_q: Sequence[float] | None = None,
        require_arms: bool = True,
    ) -> dict[str, Any]:
        if self.completed and self.result is not None:
            return dict(self.result)

        now_f = float(now)
        if self.before is None:
            self._streak.clear()
            return self._status(
                completed=False, ready=False, reason='초기 수건 정보 없음',
                elapsed_s=0.0, held_s=0.0, drift_mm=None, dominance=dominance,
                area_ratio=None, arms_clear=None, judge=None,
            )

        elapsed = max(0.0, now_f - self.started_at)
        area_ratio = (
            float(total_px) / float(self.initial_px)
            if total_px is not None and self.initial_px
            else None
        )

        if elapsed < self.min_elapsed_s:
            self._streak.clear()
            return self._status(
                completed=False, ready=False, reason='초기 경과 시간 대기 중',
                elapsed_s=elapsed, held_s=0.0, drift_mm=None, dominance=dominance,
                area_ratio=area_ratio, arms_clear=None, judge=None,
            )

        j = judge_fold(self.before, geom, folds=self.folds)
        if not j.get('success'):
            self._streak.clear()
            return self._status(
                completed=False, ready=False, reason=j.get('reason') or '접기 기준 미달',
                elapsed_s=elapsed, held_s=0.0, drift_mm=None, dominance=dominance,
                area_ratio=area_ratio, arms_clear=None, judge=j,
            )

        if float(dominance) < self.min_dominance:
            self._streak.clear()
            return self._status(
                completed=False, ready=False, reason='팔 또는 조각으로 수건 영역이 나뉨',
                elapsed_s=elapsed, held_s=0.0, drift_mm=None, dominance=dominance,
                area_ratio=area_ratio, arms_clear=None, judge=j,
            )

        if area_ratio is not None and area_ratio > self.max_total_area_ratio:
            self._streak.clear()
            return self._status(
                completed=False, ready=False, reason='전체 밝은 영역 비율 초과',
                elapsed_s=elapsed, held_s=0.0, drift_mm=None, dominance=dominance,
                area_ratio=area_ratio, arms_clear=None, judge=j,
            )

        arms_clear: bool | None = None
        if left_q is not None and right_q is not None:
            tL = tip_fk('left', left_q)
            tR = tip_fk('right', right_q)
            arms_clear = (
                tip_clear(tL, geom, margin_xy=self.margin_xy_mm, clear_z=self.clear_z_mm, park_y=self.park_y_mm)
                and tip_clear(tR, geom, margin_xy=self.margin_xy_mm, clear_z=self.clear_z_mm, park_y=self.park_y_mm)
            )
        elif require_arms:
            arms_clear = False
            self._streak.clear()
            return self._status(
                completed=False, ready=False, reason='팔 관절 상태 없음',
                elapsed_s=elapsed, held_s=0.0, drift_mm=None, dominance=dominance,
                area_ratio=area_ratio, arms_clear=False, judge=j,
            )

        if require_arms and not arms_clear:
            self._streak.clear()
            return self._status(
                completed=False, ready=False, reason='팔이 수건 위를 가리고 있음',
                elapsed_s=elapsed, held_s=0.0, drift_mm=None, dominance=dominance,
                area_ratio=area_ratio, arms_clear=False, judge=j,
            )

        center = (float(geom['center'][0]), float(geom['center'][1]))
        self._streak.append((now_f, center))
        cutoff = now_f - (self.hold_s + 0.4)
        while len(self._streak) > 1 and self._streak[0][0] < cutoff and (now_f - self._streak[1][0]) >= self.hold_s:
            self._streak.pop(0)

        def _drift(items: list[tuple[float, tuple[float, float]]]) -> float:
            if len(items) < 2:
                return 0.0
            cs = np.array([c for _, c in items], dtype=np.float64)
            return float(np.linalg.norm(cs.max(0) - cs.min(0)))

        drift = _drift(self._streak)
        while len(self._streak) > 1 and drift > self.max_center_drift_mm:
            self._streak.pop(0)
            drift = _drift(self._streak)

        held_s = max(0.0, now_f - self._streak[0][0])
        enough_samples = len(self._streak) >= 1 if self.hold_s <= 0.0 else len(self._streak) >= 2
        if enough_samples and held_s >= self.hold_s and drift <= self.max_center_drift_mm:
            done = self._status(
                completed=True, ready=True, reason='작업 완료 확인',
                elapsed_s=elapsed, held_s=held_s, drift_mm=drift, dominance=dominance,
                area_ratio=area_ratio, arms_clear=arms_clear, judge=j,
            )
            self.completed = True
            self.result = done
            return dict(done)

        return self._status(
            completed=False, ready=True, reason='완료 상태 유지 확인 중',
            elapsed_s=elapsed, held_s=held_s, drift_mm=drift, dominance=dominance,
            area_ratio=area_ratio, arms_clear=arms_clear, judge=j,
        )


def _extract_arm_q(live: dict[str, Any] | None, arm: str) -> list[float] | None:
    if not isinstance(live, dict):
        return None
    entry = ((live.get('arms') or {}).get(arm) or {}).get('follower')
    if not isinstance(entry, dict):
        return None
    names = entry.get('names') or []
    pos = entry.get('position') or []
    try:
        return order_arm_values(names, pos, arm=arm)
    except ValueError:
        return None


def _http_json(url: str, *, method: str = 'GET', body: dict | None = None, timeout: float = 5.0) -> Any:
    data = None if body is None else json.dumps(body).encode('utf-8')
    headers = {'Content-Type': 'application/json', 'X-OMX-Panel': '1'} if body is not None else {}
    req = urllib.request.Request(url, data=data, method=method, headers=headers)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode('utf-8'))


def _http_bytes(url: str, timeout: float = 3.0) -> bytes | None:
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            return r.read()
    except (urllib.error.URLError, OSError):
        return None


def cmd_replay(a: argparse.Namespace) -> int:  # pragma: no cover - needs cv2 and pandas
    import cv2
    import pandas as pd

    calib = find_calib_file(a.calib)
    if not calib:
        print('보정 파일(calib.json / calib3d.json)을 찾지 못했습니다. --calib 로 지정하세요.', file=sys.stderr)
        return 1
    H = load_homography(calib)

    info = json.load(open(os.path.join(a.dataset, 'meta', 'info.json'), encoding='utf-8'))
    fps = float(info['fps'])
    dfs = [pd.read_parquet(f) for f in sorted(glob.glob(os.path.join(a.dataset, 'data', '*', '*.parquet')))]
    df = pd.concat(dfs, ignore_index=True)
    eps = df['episode_index'].values
    states = np.stack(df['observation.state'].values).astype(np.float64)

    target_eps = sorted(a.episodes) if a.episodes else [int(e) for e in sorted(np.unique(eps))]
    bounds: dict[int, tuple[int, int]] = {}
    need: set[int] = set()
    for ep in target_eps:
        m = np.where(eps == ep)[0]
        if len(m) == 0:
            continue
        lo, hi = int(m[0]), int(m[-1])
        bounds[ep] = (lo, hi)
        need.add(lo)
        need.add(hi)
        for idx in range(lo, hi + 1, a.step):
            need.add(idx)

    vpaths = (
        sorted(glob.glob(os.path.join(a.dataset, 'videos', 'observation.images.rgb.top', '*', '*.mp4')))
        or sorted(glob.glob(os.path.join(a.dataset, 'videos', 'observation.images.top', '*', '*.mp4')))
    )
    if not vpaths:
        print(f'top 카메라 영상을 찾지 못했습니다: {a.dataset}', file=sys.stderr)
        return 1

    analyses: dict[int, dict[str, Any]] = {}
    gidx = 0
    for vp in vpaths:
        cap = cv2.VideoCapture(vp)
        while True:
            if not cap.grab():
                break
            if gidx in need:
                ok, fr = cap.retrieve()
                if ok and fr is not None:
                    analyses[gidx] = cloth_analysis(fr, H)
            gidx += 1
        cap.release()

    rows = []
    end_ok_total = 0
    end_ok_trig = 0
    fp_fail = 0
    early_list = []

    for ep, (lo, hi) in bounds.items():
        n = hi - lo + 1
        a0 = analyses[lo]
        a_end = analyses[hi]
        g0 = a0['geometry']
        g_end = a_end['geometry']
        end_judge = judge_fold(g0, g_end, folds=2) if g0 else {'success': False, 'reason': '시작 수건 없음'}
        end_ok = bool(end_judge.get('success'))

        watcher = CompletionWatcher(folds=2, min_elapsed_s=a.min_elapsed_s, hold_s=a.hold_s)
        trig = None
        if g0 is not None:
            watcher.set_initial(g0, total_px=a0['total_px'], started_at=0.0)
            for idx in range(lo, hi + 1, a.step):
                off = idx - lo
                t = off / fps
                an = analyses.get(idx)
                if not an:
                    continue
                st = states[idx]
                res = watcher.update(
                    t, an['geometry'],
                    total_px=an['total_px'], dominance=an['dominance'],
                    left_q=st[:6], right_q=st[6:12],
                )
                if res['completed']:
                    trig = {'offset': off, 'time_s': round(t, 2), 'progress': round(off / n, 3), 'judge': res['judge']}
                    break

        if end_ok:
            end_ok_total += 1
            if trig:
                end_ok_trig += 1
                if trig['progress'] < 0.70:
                    early_list.append(ep)
        elif trig:
            fp_fail += 1

        row = {
            'episode': ep,
            'frames': n,
            'duration_s': round(n / fps, 2),
            'end_ok': end_ok,
            'triggered': trig is not None,
            'trigger': trig,
        }
        rows.append(row)
        t_str = f"{trig['time_s']:5.1f}s ({trig['progress']*100:4.0f}%)" if trig else '   -        '
        print(f'ep {ep:2d} ({n / fps:4.1f}s): end_ok={str(end_ok):5s} | trig={t_str}')

    summary = {
        'dataset': os.path.abspath(a.dataset),
        'calib': os.path.abspath(calib),
        'episodes': len(rows),
        'end_ok': end_ok_total,
        'detected_on_end_ok': end_ok_trig,
        'false_positive_on_fail': fp_fail,
        'early_triggers': early_list,
        'rows': rows,
    }
    print(f'요약: 성공 에피소드 감지 {end_ok_trig}/{end_ok_total}, 실패 에피소드 오탐 {fp_fail}/{len(rows) - end_ok_total}, 조기(<70%) {len(early_list)}건')
    if a.json:
        with open(a.json, 'w', encoding='utf-8') as f:
            json.dump(summary, f, ensure_ascii=False, indent=2)
    return 0


def cmd_watch(a: argparse.Namespace) -> int:  # pragma: no cover - needs live panel and cv2
    calib = find_calib_file(a.calib)
    if not calib:
        print('보정 파일(calib.json / calib3d.json)을 찾지 못했습니다. --calib 로 지정하세요.', file=sys.stderr)
        return 1
    H = load_homography(calib)
    panel = a.panel.rstrip('/')

    watcher = CompletionWatcher(folds=2, min_elapsed_s=a.min_elapsed_s, hold_s=a.hold_s)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 5.0:
        jpg = _http_bytes(f'{panel}/snapshot/top')
        bgr = decode_jpeg(jpg) if jpg else None
        if bgr is not None:
            a0 = cloth_analysis(bgr, H)
            if a0['geometry'] is not None:
                watcher.set_initial(a0['geometry'], total_px=a0['total_px'], started_at=time.monotonic())
                g0 = a0['geometry']
                print(f'초기 수건 확인: 폭 {g0["width"]:.0f} 깊이 {g0["depth"]:.0f} mm (hold {a.hold_s}s, 최소 {a.min_elapsed_s}s)', flush=True)
                break
        time.sleep(0.25)
    else:
        print('실패: 시작 시 위 카메라에서 수건을 찾지 못했습니다.', file=sys.stderr)
        return 1

    period = 1.0 / max(1.0, float(a.rate_hz))
    deadline = time.monotonic() + float(a.timeout_s)
    while time.monotonic() < deadline:
        t_loop = time.monotonic()
        jpg = _http_bytes(f'{panel}/snapshot/top')
        bgr = decode_jpeg(jpg) if jpg else None
        try:
            live = (_http_json(f'{panel}/api/live') or {}).get('live')
        except (urllib.error.URLError, OSError, ValueError):
            live = None
        if bgr is not None:
            an = cloth_analysis(bgr, H)
            l_q = _extract_arm_q(live, 'left')
            r_q = _extract_arm_q(live, 'right')
            st = watcher.update(
                time.monotonic(), an['geometry'],
                total_px=an['total_px'], dominance=an['dominance'],
                left_q=l_q, right_q=r_q,
            )
            if st['completed']:
                print(f'작업 완료 인식 ({st["elapsed_s"]:.1f}초): {json.dumps(st["judge"], ensure_ascii=False)}', flush=True)
                if a.dry_run:
                    print('--dry-run: 추론 정지와 시작 자세 복귀를 건너뜁니다.', flush=True)
                    return 0
                out = _http_json(f'{panel}/api/cyclo', method='POST', body={'op': 'infer', 'action': 'stop'}, timeout=15.0)
                if not out.get('success'):
                    print(f'추론 정지 실패({out.get("message")}). 팔을 움직이지 않습니다.', file=sys.stderr)
                    return 1
                gate_deadline = time.monotonic() + 5.0
                while time.monotonic() < gate_deadline:
                    try:
                        lv = (_http_json(f'{panel}/api/live') or {}).get('live') or {}
                    except (urllib.error.URLError, OSError, ValueError):
                        lv = {}
                    gate = ((lv.get('topics') or {}).get('gate') or {}).get('data') or {}
                    if gate.get('blocked'):
                        print(f'정책 관문이 막혀 있어 복귀하지 않습니다: {gate.get("blocked")}', file=sys.stderr)
                        return 1
                    if not gate.get('active') and not gate.get('stopping'):
                        break
                    time.sleep(0.15)
                else:
                    print('관문이 5초 안에 대기 상태가 되지 않아 복귀하지 않습니다.', file=sys.stderr)
                    return 1
                rc = subprocess.call([os.path.join(REPO, 'omx'), 'return-start', '--pose', a.pose, '-y'])
                return rc
        time.sleep(max(0.0, period - (time.monotonic() - t_loop)))

    print('시간 초과: 완료를 인식하지 못했습니다.', file=sys.stderr)
    return 1


def main(argv: Sequence[str] | None = None) -> int:  # pragma: no cover - CLI entry
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='command', required=True)

    rep = sub.add_parser('replay', help='LeRobot v3 데이터셋의 위 카메라 영상으로 완료 감지를 시험한다')
    rep.add_argument('--dataset', required=True)
    rep.add_argument('--calib')
    rep.add_argument('--episodes', type=int, nargs='*')
    rep.add_argument('--hold-s', type=float, default=1.3)
    rep.add_argument('--min-elapsed-s', type=float, default=8.0)
    rep.add_argument('--step', type=int, default=5)
    rep.add_argument('--json')

    wat = sub.add_parser('watch', help='실행 중인 조작판에서 위 카메라를 보며 완료 시 정지 후 start 자세로 복귀한다')
    wat.add_argument('--calib')
    wat.add_argument('--panel', default='http://127.0.0.1:7070')
    wat.add_argument('--pose', default='start')
    wat.add_argument('--hold-s', type=float, default=1.3)
    wat.add_argument('--min-elapsed-s', type=float, default=8.0)
    wat.add_argument('--timeout-s', type=float, default=60.0)
    wat.add_argument('--rate-hz', type=float, default=4.0)
    wat.add_argument('--dry-run', action='store_true')

    a = ap.parse_args(argv)
    if a.command == 'replay':
        return cmd_replay(a)
    return cmd_watch(a)


if __name__ == '__main__':
    raise SystemExit(main())
