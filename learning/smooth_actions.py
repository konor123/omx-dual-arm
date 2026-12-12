#!/usr/bin/env python3
"""LeRobot v3 데이터셋의 팔 관절 행동에서 고주파 손떨림·노이즈를 줄여 새 데이터셋으로 만든다.

리더 시연의 팔 관절(1~5번) 행동만 영위상 저역 통과 필터(기본 2.5 Hz 2차 Butterworth 또는
Savitzky-Golay)로 고르게 만들고, 그리퍼 여닫기 명령(gripper_joint_1)은 그대로 둔다.
실행 전후의 관절 가속도·저크 크기와 잡기 순간 손끝 높이 변화를 함께 계산한다.

    python smooth_actions.py --dataset <원본> --out <새 폴더> [--limits configs/dual_arm.yaml]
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
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from clip_actions import bounds  # noqa: E402
from omx_lerobot import ACTION_KEY, DUAL_JOINTS, STATE_KEY, check_feature_names  # noqa: E402
import real_towel as rt  # noqa: E402

ARM_COLS = (0, 1, 2, 3, 4, 6, 7, 8, 9, 10)
GRIPPER_COLS = (5, 11)
DEFAULT_METHOD = 'butter'
DEFAULT_CUTOFF_HZ = 2.5
DEFAULT_WINDOW = 7
DEFAULT_POLY = 3


def butter2_filtfilt(x: np.ndarray, cutoff_hz: float, fps: float) -> np.ndarray:
    """영위상 2차 Butterworth 저역 통과 필터(SciPy 불필요, 홀수 반사 패딩)."""
    arr = np.asarray(x, dtype=np.float64)
    was_1d = arr.ndim == 1
    if was_1d:
        arr = arr[:, None]
    elif arr.ndim != 2:
        raise ValueError(f'1차원 또는 2차원 배열이 필요합니다: {arr.shape}')

    if not math.isfinite(fps) or fps <= 0.0:
        raise ValueError(f'fps는 0보다 큰 유한한 수여야 합니다: {fps}')
    if not math.isfinite(cutoff_hz) or not 0.0 < cutoff_hz < fps / 2.0:
        raise ValueError(f'cutoff_hz({cutoff_hz})는 (0, {fps / 2.0}) 범위여야 합니다.')

    n = arr.shape[0]
    if n < 4:
        out = arr.copy()
        return out[:, 0] if was_1d else out

    k = math.tan(math.pi * cutoff_hz / fps)
    k2 = k * k
    norm = 1.0 / (1.0 + math.sqrt(2.0) * k + k2)
    b0 = k2 * norm
    b1 = 2.0 * b0
    b2 = b0
    a1 = 2.0 * (k2 - 1.0) * norm
    a2 = (1.0 - math.sqrt(2.0) * k + k2) * norm
    z0_init = 1.0 - b0
    z1_init = b2 - a2

    pad = min(9, n - 1)
    left_pad = 2.0 * arr[0:1] - arr[1:pad + 1][::-1]
    right_pad = 2.0 * arr[-1:] - arr[:-1][::-1][:pad]
    padded = np.vstack([left_pad, arr, right_pad])

    def lfilter_df2t(sig: np.ndarray) -> np.ndarray:
        y = np.empty_like(sig)
        z0 = z0_init * sig[0]
        z1 = z1_init * sig[0]
        for i in range(len(sig)):
            xi = sig[i]
            yi = b0 * xi + z0
            z0 = b1 * xi - a1 * yi + z1
            z1 = b2 * xi - a2 * yi
            y[i] = yi
        return y

    y = lfilter_df2t(padded)
    y = lfilter_df2t(y[::-1])[::-1]
    out = y[pad:pad + n]
    return out[:, 0] if was_1d else out


def savgol_smooth(x: np.ndarray, window: int = DEFAULT_WINDOW, poly: int = DEFAULT_POLY) -> np.ndarray:
    """Savitzky-Golay 다항식 평활화(SciPy 불필요, 경계는 다항식 보간)."""
    arr = np.asarray(x, dtype=np.float64)
    was_1d = arr.ndim == 1
    if was_1d:
        arr = arr[:, None]
    elif arr.ndim != 2:
        raise ValueError(f'1차원 또는 2차원 배열이 필요합니다: {arr.shape}')

    if window < 3 or window % 2 == 0:
        raise ValueError(f'window는 3 이상의 홀수여야 합니다: {window}')
    if poly < 0 or poly >= window:
        raise ValueError(f'poly({poly})는 0 이상 window({window}) 미만이어야 합니다.')

    n = arr.shape[0]
    w = window
    if n < w:
        w = n if n % 2 == 1 else n - 1
        if w < 3 or w <= poly:
            out = arr.copy()
            return out[:, 0] if was_1d else out

    half = w // 2
    k = np.arange(-half, half + 1, dtype=np.float64)
    V = np.vander(k, N=poly + 1, increasing=True)
    C = np.linalg.pinv(V)
    kernel = C[0][::-1]

    out = np.empty_like(arr)
    for col in range(arr.shape[1]):
        out[half:n - half, col] = np.convolve(arr[:, col], kernel, mode='valid')
    out[:half] = (V[:half] @ C) @ arr[:w]
    out[n - half:] = (V[half + 1:] @ C) @ arr[-w:]
    return out[:, 0] if was_1d else out


def smooth_episode(
    acts: np.ndarray,
    fps: float,
    *,
    method: str = DEFAULT_METHOD,
    cutoff_hz: float = DEFAULT_CUTOFF_HZ,
    window: int = DEFAULT_WINDOW,
    poly: int = DEFAULT_POLY,
    bounds_pair: tuple[np.ndarray, np.ndarray] | None = None,
) -> np.ndarray:
    """한 에피소드의 팔 관절(ARM_COLS)만 평활화하고 그리퍼(GRIPPER_COLS)는 그대로 둔다."""
    out = np.asarray(acts, dtype=np.float64).copy()
    if out.ndim != 2 or out.shape[1] != len(DUAL_JOINTS):
        raise ValueError(f'행동 배열 모양이 (T, {len(DUAL_JOINTS)})가 아닙니다: {out.shape}')
    arm_idx = list(ARM_COLS)
    if method == 'butter':
        out[:, arm_idx] = butter2_filtfilt(out[:, arm_idx], cutoff_hz, fps)
    elif method == 'savgol':
        out[:, arm_idx] = savgol_smooth(out[:, arm_idx], window=window, poly=poly)
    else:
        raise ValueError(f'지원하지 않는 평활화 방식입니다: {method}')

    if bounds_pair is not None:
        lo, hi = bounds_pair
        out[:, arm_idx] = np.clip(out[:, arm_idx], lo[arm_idx], hi[arm_idx])
    return out


def _summary_stats(values: list[np.ndarray]) -> tuple[float, float, float]:
    if not values:
        return 0.0, 0.0, 0.0
    flat = np.concatenate([v.ravel() for v in values if v.size > 0])
    if flat.size == 0:
        return 0.0, 0.0, 0.0
    return float(flat.mean()), float(np.percentile(flat, 95)), float(flat.max())


def motion_metrics(acts: np.ndarray, episodes: np.ndarray, fps: float) -> dict[str, float]:
    """에피소드 경계를 넘지 않고 팔 관절의 속도·가속도·저크 크기를 계산한다."""
    if not math.isfinite(fps) or fps <= 0.0:
        raise ValueError(f'fps는 0보다 큰 유한한 수여야 합니다: {fps}')
    arr = np.asarray(acts, dtype=np.float64)
    eps = np.asarray(episodes)
    arm_idx = list(ARM_COLS)
    vels, accs, jerks = [], [], []
    for ep in np.unique(eps):
        x = arr[eps == ep][:, arm_idx]
        if len(x) >= 2:
            vels.append(np.abs(np.diff(x, axis=0)) * fps)
        if len(x) >= 3:
            accs.append(np.abs(np.diff(x, n=2, axis=0)) * (fps ** 2))
        if len(x) >= 4:
            jerks.append(np.abs(np.diff(x, n=3, axis=0)) * (fps ** 3))
    v_mean, v_p95, v_max = _summary_stats(vels)
    a_mean, a_p95, a_max = _summary_stats(accs)
    j_mean, _, j_max = _summary_stats(jerks)
    return {
        'vel_mean_rad_s': v_mean,
        'vel_p95_rad_s': v_p95,
        'vel_max_rad_s': v_max,
        'acc_mean_rad_s2': a_mean,
        'acc_p95_rad_s2': a_p95,
        'acc_max_rad_s2': a_max,
        'jerk_mean_rad_s3': j_mean,
        'jerk_max_rad_s3': j_max,
    }


def _pct_reduction(before: float, after: float) -> float:
    return 100.0 * (before - after) / before if before > 0.0 else 0.0


def compare_metrics(
    before: np.ndarray,
    after: np.ndarray,
    episodes: np.ndarray,
    fps: float,
) -> dict:
    """평활화 전후의 가속도·저크 감소율, 관절·손끝 변위, 잡기 높이 오차를 비교한다."""
    b_arr = np.asarray(before, dtype=np.float64)
    a_arr = np.asarray(after, dtype=np.float64)
    eps = np.asarray(episodes)
    m_before = motion_metrics(b_arr, eps, fps)
    m_after = motion_metrics(a_arr, eps, fps)

    arm_idx = list(ARM_COLS)
    grip_idx = list(GRIPPER_COLS)
    arm_diff = np.degrees(np.abs(a_arr[:, arm_idx] - b_arr[:, arm_idx]))
    grip_diff = float(np.abs(a_arr[:, grip_idx] - b_arr[:, grip_idx]).max()) if len(b_arr) else 0.0

    tip_diffs = []
    for arm, sl in (('left', slice(0, 6)), ('right', slice(6, 12))):
        p_b = np.array([rt.fk(arm, q) for q in b_arr[:, sl]])
        p_a = np.array([rt.fk(arm, q) for q in a_arr[:, sl]])
        if len(p_b):
            tip_diffs.append(np.linalg.norm(p_a - p_b, axis=1))
    tip_flat = np.concatenate(tip_diffs) if tip_diffs else np.zeros(0)

    dz_grasp = []
    for ep in np.unique(eps):
        m = eps == ep
        b_ep, a_ep = b_arr[m], a_arr[m]
        for arm, sl, gcol in (('left', slice(0, 6), 5), ('right', slice(6, 12), 11)):
            g = b_ep[:, gcol]
            closing = np.where((g[1:] < -0.1) & (g[:-1] >= -0.1))[0] + 1
            for ci in closing:
                for k in range(max(0, ci - 2), min(len(b_ep), ci + 3)):
                    zb = rt.fk(arm, b_ep[k, sl])[2]
                    za = rt.fk(arm, a_ep[k, sl])[2]
                    dz_grasp.append(abs(za - zb))

    return {
        'before': m_before,
        'after': m_after,
        'reduction_pct': {
            'acc_mean_pct': _pct_reduction(m_before['acc_mean_rad_s2'], m_after['acc_mean_rad_s2']),
            'acc_p95_pct': _pct_reduction(m_before['acc_p95_rad_s2'], m_after['acc_p95_rad_s2']),
            'acc_max_pct': _pct_reduction(m_before['acc_max_rad_s2'], m_after['acc_max_rad_s2']),
            'jerk_mean_pct': _pct_reduction(m_before['jerk_mean_rad_s3'], m_after['jerk_mean_rad_s3']),
        },
        'arm_diff_deg': {
            'mean': float(arm_diff.mean()) if arm_diff.size else 0.0,
            'p95': float(np.percentile(arm_diff, 95)) if arm_diff.size else 0.0,
            'max': float(arm_diff.max()) if arm_diff.size else 0.0,
        },
        'gripper_max_diff_rad': grip_diff,
        'tip_diff_mm': {
            'mean': float(tip_flat.mean()) if tip_flat.size else 0.0,
            'p95': float(np.percentile(tip_flat, 95)) if tip_flat.size else 0.0,
            'max': float(tip_flat.max()) if tip_flat.size else 0.0,
        },
        'grasp_tip_z_diff_mm': {
            'mean': float(np.mean(dz_grasp)) if dz_grasp else 0.0,
            'p95': float(np.percentile(dz_grasp, 95)) if dz_grasp else 0.0,
            'max': float(np.max(dz_grasp)) if dz_grasp else 0.0,
            'samples': len(dz_grasp),
        },
    }


def _check_dataset_meta(root: str) -> dict:
    info_path = os.path.join(root, 'meta', 'info.json')
    if not os.path.isfile(info_path):
        raise SystemExit(f'LeRobot v3.0 데이터셋이 아닙니다(meta/info.json 없음): {root}')
    with open(info_path, encoding='utf-8') as f:
        info = json.load(f)
    if info.get('codebase_version') != 'v3.0':
        raise SystemExit(f'데이터셋 형식이 v3.0이 아닙니다: {info.get("codebase_version")}')
    feats = info.get('features') or {}
    for key in (STATE_KEY, ACTION_KEY):
        if key not in feats:
            raise SystemExit(f'데이터셋에 {key}가 없습니다.')
        try:
            check_feature_names(feats[key].get('names') or [], key)
        except ValueError as exc:
            raise SystemExit(str(exc)) from exc
    return info


def main(argv=None) -> int:
    import pandas as pd
    import yaml

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dataset', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--method', choices=('butter', 'savgol'), default=DEFAULT_METHOD)
    ap.add_argument('--cutoff-hz', type=float, default=DEFAULT_CUTOFF_HZ)
    ap.add_argument('--window', type=int, default=DEFAULT_WINDOW)
    ap.add_argument('--poly', type=int, default=DEFAULT_POLY)
    ap.add_argument('--limits', help='configs/dual_arm.yaml (주면 팔 관절을 관문 범위 안쪽으로 자른다)')
    ap.add_argument('--margin', type=float, default=0.01)
    ap.add_argument('--report', help='전후 비교 결과를 JSON으로 남길 파일')
    ap.add_argument('--overwrite', action='store_true')
    a = ap.parse_args(argv)

    info = _check_dataset_meta(a.dataset)
    fps = float(info['fps'])

    if os.path.exists(a.out):
        if not a.overwrite:
            raise SystemExit(f'{a.out}가 이미 있습니다.')
        shutil.rmtree(a.out)
    shutil.copytree(a.dataset, a.out)

    bounds_pair = None
    if a.limits:
        with open(a.limits, encoding='utf-8') as f:
            bounds_pair = bounds(yaml.safe_load(f)['limits'], a.margin)

    parquet_files = sorted(glob.glob(os.path.join(a.out, 'data', '*', '*.parquet')))
    if not parquet_files:
        raise SystemExit(f'parquet 파일이 없습니다: {a.out}')

    dfs = [pd.read_parquet(f) for f in parquet_files]
    lengths = [len(d) for d in dfs]
    before = np.concatenate([np.stack(d[ACTION_KEY].values).astype(np.float64) for d in dfs], axis=0)
    episodes = np.concatenate([d['episode_index'].values for d in dfs], axis=0)

    after = before.copy()
    for ep in np.unique(episodes):
        m = episodes == ep
        after[m] = smooth_episode(
            before[m], fps,
            method=a.method, cutoff_hz=a.cutoff_hz, window=a.window, poly=a.poly,
            bounds_pair=bounds_pair,
        )

    offset = 0
    for f, df, n_rows in zip(parquet_files, dfs, lengths):
        chunk = after[offset:offset + n_rows].astype(np.float32)
        df[ACTION_KEY] = list(chunk)
        df.to_parquet(f, index=False)
        offset += n_rows

    acts32 = after.astype(np.float32)
    stats_path = os.path.join(a.out, 'meta', 'stats.json')
    if os.path.isfile(stats_path):
        with open(stats_path, encoding='utf-8') as f:
            stats = json.load(f)
        s = stats[ACTION_KEY]
        s['min'], s['max'] = acts32.min(0).tolist(), acts32.max(0).tolist()
        s['mean'], s['std'] = acts32.mean(0).tolist(), acts32.std(0).tolist()
        for q in [k for k in s if k.startswith('q') and k[1:].isdigit()]:
            s[q] = np.quantile(acts32, int(q[1:]) / 100, axis=0).tolist()
        with open(stats_path, 'w', encoding='utf-8') as f:
            json.dump(stats, f, indent=1)

    rep = compare_metrics(before, after, episodes, fps)
    rep['config'] = {
        'dataset': os.path.abspath(a.dataset),
        'out': os.path.abspath(a.out),
        'fps': fps,
        'episodes': int(len(np.unique(episodes))),
        'frames': int(len(before)),
        'method': a.method,
        'cutoff_hz': a.cutoff_hz if a.method == 'butter' else None,
        'window': a.window if a.method == 'savgol' else None,
        'poly': a.poly if a.method == 'savgol' else None,
        'limits': os.path.abspath(a.limits) if a.limits else None,
    }
    if a.report:
        with open(a.report, 'w', encoding='utf-8') as f:
            json.dump(rep, f, ensure_ascii=False, indent=2)

    mb, ma, red = rep['before'], rep['after'], rep['reduction_pct']
    dz = rep['grasp_tip_z_diff_mm']
    print(f'평활화 완료 ({a.method}, {len(np.unique(episodes))}개 에피소드, {len(before)}프레임, {fps:g} fps)')
    print(f'  팔 가속도 |acc| (rad/s^2): 평균 {mb["acc_mean_rad_s2"]:.3f} -> {ma["acc_mean_rad_s2"]:.3f} '
          f'({red["acc_mean_pct"]:.1f}% 감소), p95 {mb["acc_p95_rad_s2"]:.3f} -> {ma["acc_p95_rad_s2"]:.3f}, '
          f'최대 {mb["acc_max_rad_s2"]:.3f} -> {ma["acc_max_rad_s2"]:.3f}')
    print(f'  팔 저크 |jerk| (rad/s^3): 평균 {mb["jerk_mean_rad_s3"]:.2f} -> {ma["jerk_mean_rad_s3"]:.2f} '
          f'({red["jerk_mean_pct"]:.1f}% 감소)')
    print(f'  변화량: 팔 관절 평균 {rep["arm_diff_deg"]["mean"]:.2f}° 최대 {rep["arm_diff_deg"]["max"]:.2f}°, '
          f'손끝 최대 {rep["tip_diff_mm"]["max"]:.1f} mm, 그리퍼 최대 차이 {rep["gripper_max_diff_rad"]:.6f} rad')
    print(f'  잡기 순간 손끝 Z 차이({dz["samples"]}점): 평균 {dz["mean"]:.2f} mm, p95 {dz["p95"]:.2f} mm, 최대 {dz["max"]:.2f} mm')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
