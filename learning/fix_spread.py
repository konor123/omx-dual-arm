#!/usr/bin/env python3
"""첫 번째로 두 손이 수건을 함께 쥔 동안 손끝 간격이 벌어지지 않도록 행동을 고친 데이터셋을 만든다.

사람 리더 시연은 두 손으로 쥔 뒤 수건을 당겨 펴느라 손끝 간격이 평균 19 mm(최대 51 mm) 벌어진다.
이를 배운 정책은 위치 오차까지 더해 너무 벌리다 수건을 놓친다. 두 손이 모두 쥔 구간에서 간격이
쥔 순간보다 커지면 두 팔의 1번 관절(베이스 회전)만 같은 거리씩 안쪽으로 돌려 간격을 쥔 순간 값으로
둔다. 손끝의 앞뒤 거리(반경)·높이·기울기는 그대로다. 구간이 끝나면 보정을 TAPER 프레임에 걸쳐 0으로
줄인다. 끝으로 행동을 관문 limits 안쪽으로 자른다(clip_actions.py와 같다).

    python fix_spread.py --dataset <원본> --out <새 폴더> --limits configs/dual_arm.yaml
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import shutil
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from clip_actions import bounds  # noqa: E402
from omx_lerobot import ACTION_KEY, DUAL_JOINTS  # noqa: E402
import real_towel as rt  # noqa: E402

OPEN_ABOVE = 0.0         # 그리퍼 명령이 이보다 크면 연 것(시연 왼손은 접근 때 0~0.8로 조금만 연다)
CLOSED_BELOW = -0.1      # 이보다 작으면 닫은 것(쥘 때 약 -0.19). 팔로워 그리퍼 값은 천을 쥐어도 빈손과 비슷해 쓰지 않는다
MAX_DQ = 0.17            # 한 프레임 1번 관절 보정 상한(rad, 약 10°)
FRONT_Y = 110.0          # 두 손끝이 모두 축 앞 이 거리보다 멀 때만(쉬는 자세 손끝 y 약 64)
SLACK = 2.0              # 이만큼 넘게 벌어질 때만 고친다(mm)
TAPER = 10               # 구간 뒤 보정을 줄이는 프레임 수
MIN_FRAMES = 3           # 이보다 짧은 쥐기 구간은 잡음으로 본다


def tips(acts: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    L = np.array([rt.fk('left', q) for q in acts[:, 0:6]])
    R = np.array([rt.fk('right', q) for q in acts[:, 6:12]])
    return L, R


def holding(cmd: np.ndarray, front: np.ndarray) -> np.ndarray:
    """한 팔이 천을 쥐고 있는 프레임: 앞에서 그리퍼를 연(OPEN_ABOVE 초과) 뒤 닫은(CLOSED_BELOW 미만) 때부터
    다시 열 때까지. 닫힌 채 접근한 팔은 쥔 것으로 보지 않는다."""
    out = np.zeros(len(cmd), bool)
    armed = held = False
    for i, (c, f) in enumerate(zip(cmd, front)):
        if c > OPEN_ABOVE:
            held, armed = False, bool(f)
        elif c < CLOSED_BELOW and armed and f:
            held = True
        out[i] = held and f
    return out


def segments(acts: np.ndarray, L: np.ndarray, R: np.ndarray) -> list[tuple[int, int]]:
    """두 손이 모두 천을 쥐고 앞에 있는 연속 구간 [시작, 끝)."""
    both = holding(acts[:, 5], L[:, 1] > FRONT_Y) & holding(acts[:, 11], R[:, 1] > FRONT_Y)
    out, start = [], None
    for i, b in enumerate(both):
        if b and start is None:
            start = i
        elif not b and start is not None:
            out.append((start, i))
            start = None
    if start is not None:
        out.append((start, len(both)))
    return out


def tip_after_yaw(arm: str, q: np.ndarray, dq1: float) -> np.ndarray:
    qq = q.copy()
    qq[0] += dq1
    return np.array(rt.fk(arm, qq))


def squeeze(qL: np.ndarray, qR: np.ndarray, target: float) -> tuple[float, float]:
    """두 팔 1번 관절 보정량(dq1L, dq1R): 두 손끝 xy 간격이 target이 되게, 두 손끝이 안쪽으로 같은 호 길이만큼.

    왼팔은 +x 쪽으로(1번 관절 음수 방향), 오른팔은 -x 쪽으로(양수 방향) 돈다."""
    rl = math.hypot(*np.subtract(rt.fk('left', qL)[:2], (rt.BASE_X['left'], 0.0)))
    rr = math.hypot(*np.subtract(rt.fk('right', qR)[:2], (rt.BASE_X['right'], 0.0)))

    def gap(s):  # s: 손끝이 안쪽으로 움직인 호 길이 mm
        a = tip_after_yaw('left', qL, -s / rl)
        b = tip_after_yaw('right', qR, s / rr)
        return float(np.hypot(*(b - a)[:2]))

    if gap(0.0) <= target:
        return 0.0, 0.0
    lo, hi = 0.0, 80.0
    for _ in range(40):
        mid = (lo + hi) / 2
        if gap(mid) > target:
            lo = mid
        else:
            hi = mid
    s = (lo + hi) / 2
    return -s / rl, s / rr


def fix_episode(acts: np.ndarray, states: np.ndarray) -> tuple[np.ndarray, dict]:
    acts = acts.astype(np.float64).copy()
    L, R = tips(acts)
    dq = np.zeros((len(acts), 2))
    worst = 0.0
    segs = [sg for sg in segments(acts, L, R) if sg[1] - sg[0] >= MIN_FRAMES][:1]   # 첫 번째 두 손 쥐기(반 접기 1)만
    for a, b in segs:
        d0 = float(np.hypot(*(R[a] - L[a])[:2]))
        for i in range(a, b):
            d = float(np.hypot(*(R[i] - L[i])[:2]))
            if d > d0 + SLACK:
                dq[i] = np.clip(squeeze(acts[i, 0:6], acts[i, 6:12], d0), -MAX_DQ, MAX_DQ)
                worst = max(worst, d - d0)
        last = dq[b - 1].copy()
        for k in range(1, TAPER + 1):
            if b - 1 + k >= len(acts):
                break
            if np.any(dq[b - 1 + k]):
                break
            dq[b - 1 + k] = last * (1 - k / TAPER)
    acts[:, 0] += dq[:, 0]
    acts[:, 6] += dq[:, 1]
    return acts, {'segments': len(segs), 'frames': int(np.any(dq != 0, axis=1).sum()),
                  'max_spread_mm': worst, 'max_dq1_deg': float(np.degrees(np.abs(dq).max())) if len(dq) else 0.0}


def main(argv=None) -> int:
    import pandas as pd
    import yaml

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dataset', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--limits', required=True)
    ap.add_argument('--margin', type=float, default=0.01)
    ap.add_argument('--overwrite', action='store_true')
    a = ap.parse_args(argv)
    if os.path.exists(a.out):
        if not a.overwrite:
            raise SystemExit(f'{a.out}가 이미 있습니다.')
        shutil.rmtree(a.out)
    shutil.copytree(a.dataset, a.out)
    lo, hi = bounds(yaml.safe_load(open(a.limits))['limits'], a.margin)

    all_acts, fixed, total, clipped = [], 0, 0, 0
    for f in sorted(glob.glob(os.path.join(a.out, 'data', '*', '*.parquet'))):
        df = pd.read_parquet(f)
        acts = np.stack(df[ACTION_KEY].values).astype(np.float64)
        states = np.stack(df['observation.state'].values).astype(np.float64)
        eps = df['episode_index'].values
        out = acts.copy()
        for e in np.unique(eps):
            m = eps == e
            new, info = fix_episode(acts[m], states[m])
            out[m] = new
            fixed += info['frames']
            print(f'에피소드 {e}: 쥔 구간 {info["segments"]}, 고친 프레임 {info["frames"]}, 벌어짐 최대 {info["max_spread_mm"]:.0f} mm, '
                  f'1번 관절 보정 최대 {info["max_dq1_deg"]:.1f}°', flush=True)
        c = np.clip(out, lo, hi)
        clipped += int(np.any(c != out, axis=1).sum())
        total += len(c)
        df[ACTION_KEY] = list(c.astype(np.float32))
        df.to_parquet(f, index=False)
        all_acts.append(c)

    acts = np.concatenate(all_acts)
    stats_path = os.path.join(a.out, 'meta', 'stats.json')
    stats = json.load(open(stats_path))
    s = stats[ACTION_KEY]
    s['min'], s['max'] = acts.min(0).tolist(), acts.max(0).tolist()
    s['mean'], s['std'] = acts.mean(0).tolist(), acts.std(0).tolist()
    for q in [k for k in s if k.startswith('q') and k[1:].isdigit()]:
        s[q] = np.quantile(acts, int(q[1:]) / 100, axis=0).tolist()
    json.dump(stats, open(stats_path, 'w'), indent=1)
    print(f'간격 보정 프레임 {fixed}/{total}, 관문 범위로 자른 프레임 {clipped}/{total}')
    print('관절 순서:', ', '.join(DUAL_JOINTS))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
