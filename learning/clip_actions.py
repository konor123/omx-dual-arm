#!/usr/bin/env python3
"""LeRobot v3 데이터셋의 행동을 정책 명령 관문 limits 안쪽으로 잘라 새 데이터셋으로 복사한다.

리더로 녹화한 행동은 리더 관절 값이라, 팔로워가 갈 수 없는 값(쉬는 자세의 2번 관절 -121°,
천을 쥔 그리퍼 -0.19)이 들어 있다. 이 값을 배운 정책은 관문에서 거부되어 팔이 움직이지 않는다.

    python clip_actions.py --dataset <원본> --out <새 폴더> --limits configs/dual_arm.yaml [--margin 0.01]
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import shutil
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from omx_lerobot import ACTION_KEY, DUAL_JOINTS  # noqa: E402


def bounds(limits: dict, margin: float) -> tuple[np.ndarray, np.ndarray]:
    """dual_arm.yaml limits -> DUAL_JOINTS 순서의 하한·상한(margin만큼 안쪽)."""
    lo, hi = [], []
    for name in DUAL_JOINTS:
        arm, joint = name.split('_', 1)
        table = limits[arm] if arm in limits else limits
        a, b = table[joint]
        lo.append(a + margin)
        hi.append(b - margin)
    return np.array(lo), np.array(hi)


def main(argv=None) -> int:
    import pandas as pd
    import yaml

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dataset', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--limits', required=True, help='configs/dual_arm.yaml')
    ap.add_argument('--margin', type=float, default=0.01)
    ap.add_argument('--overwrite', action='store_true')
    a = ap.parse_args(argv)

    if os.path.exists(a.out):
        if not a.overwrite:
            raise SystemExit(f'{a.out}가 이미 있습니다.')
        shutil.rmtree(a.out)
    shutil.copytree(a.dataset, a.out)
    lo, hi = bounds(yaml.safe_load(open(a.limits))['limits'], a.margin)

    all_actions, changed, total = [], 0, 0
    per_joint = np.zeros(len(DUAL_JOINTS), int)
    for f in sorted(glob.glob(os.path.join(a.out, 'data', '*', '*.parquet'))):
        df = pd.read_parquet(f)
        act = np.stack(df[ACTION_KEY].values).astype(np.float32)
        clipped = np.clip(act, lo, hi).astype(np.float32)
        diff = clipped != act
        per_joint += diff.sum(0)
        changed += int(diff.any(1).sum())
        total += len(act)
        df[ACTION_KEY] = list(clipped)
        df.to_parquet(f, index=False)
        all_actions.append(clipped)

    acts = np.concatenate(all_actions)
    stats_path = os.path.join(a.out, 'meta', 'stats.json')
    stats = json.load(open(stats_path))
    s = stats[ACTION_KEY]
    s['min'], s['max'] = acts.min(0).tolist(), acts.max(0).tolist()
    s['mean'], s['std'] = acts.mean(0).tolist(), acts.std(0).tolist()
    for q in [k for k in s if k.startswith('q')]:
        try:
            s[q] = np.quantile(acts, float('0.' + q[1:]) if len(q) > 1 else 0.5, axis=0).tolist()
        except ValueError:
            pass
    json.dump(stats, open(stats_path, 'w'), indent=1)
    print(f'잘린 프레임 {changed}/{total} ({100 * changed / total:.1f}%)')
    for name, n in zip(DUAL_JOINTS, per_joint):
        if n:
            print(f'  {name}: {n}프레임')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
