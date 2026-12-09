#!/usr/bin/env python3
"""시뮬레이션에서 다시 배우는 데 필요한 값을 한 폴더로 모은다(시연 데이터셋 + 카메라 보정 + 배치 + 수건).

    python sim_package.py --dataset <Cyclo 변환 LeRobot v3 폴더> --calib <real_towel calib.json>
                          --rosbag <녹화 원본 폴더> --out <패키지 폴더>

만드는 것
  layout.json        좌표계, 두 팔 베이스, 바닥, 관문 limits, 그리퍼 값
  robot/omx_f.urdf   녹화 원본에 들어 있던 팔 모델(한 팔), 두 팔은 layout의 베이스에 놓는다
  cameras/top.json   위 카메라 P(3x4), 내부 K, 자세 R·t, 화소 잔차(real_towel calib3d)
  cameras/side.json  옆 카메라 P: 시연 첫 프레임의 수건 네 꼭짓점(위 카메라로 mm)으로 맞춘다(팔을 움직이지 않는다)
  episodes.csv       에피소드마다 길이, 첫·끝 프레임의 수건 자리·크기·기울기(위 카메라), 접기 판정
  tracking.json      명령(행동) → 팔로워 상태의 지연과 오차(관절별)
  README.md          단위, 출처, 확인하지 않은 값
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import shutil
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import real_towel as rt  # noqa: E402
from omx_lerobot import ACTION_KEY, IMAGE_KEYS, STATE_KEY, cyclo_image_key  # noqa: E402

JOINTS = rt.JOINTS


def decompose(P: np.ndarray) -> dict:
    """P = K [R | t] (작업대 m -> 화소). K는 위삼각, 초점 양수."""
    M = P[:, :3]
    # RQ 분해
    q, r = np.linalg.qr(np.flipud(M).T)
    K = np.flipud(np.fliplr(r.T))
    R = np.flipud(q.T)
    S = np.diag(np.sign(np.diag(K)))
    K, R = K @ S, S @ R
    t = np.linalg.solve(K, P[:, 3])
    if np.linalg.det(R) < 0:
        R, t = -R, -t
    scale = K[2, 2]
    K = K / scale
    C = -R.T @ t
    return {'K': K.tolist(), 'R': R.tolist(), 't_m': t.tolist(), 'center_m': C.tolist(),
            'note': 'P ~ K [R | t], 작업대 좌표 m. 왜곡 계수는 맞추지 않았다(0으로 둔다).'}


def frame_rgb(item, cam):
    for key in (IMAGE_KEYS[cam], cyclo_image_key(cam)):
        if key in item:
            img = item[key]
            arr = img.numpy() if hasattr(img, 'numpy') else np.asarray(img)
            if arr.shape[0] == 3:
                arr = arr.transpose(1, 2, 0)
            if arr.dtype != np.uint8:
                arr = (np.clip(arr, 0, 1) * 255).astype(np.uint8)
            return arr
    raise KeyError(cam)


def quad_px(mask):
    """마스크 가장 큰 덩어리를 네 꼭짓점으로 어림한다(볼록 껍질을 줄여 4점이 될 때까지)."""
    import cv2
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cs:
        return None
    hull = cv2.convexHull(max(cs, key=cv2.contourArea))
    peri = cv2.arcLength(hull, True)
    for eps in np.linspace(0.01, 0.08, 15):
        q = cv2.approxPolyDP(hull, eps * peri, True)
        if len(q) == 4:
            return q.reshape(4, 2).astype(float)
    return None


def order_corners(pts, near_is_low):
    """(가까운 왼쪽, 가까운 오른쪽, 먼 오른쪽, 먼 왼쪽). near_is_low: 가까운 쪽 좌표가 작은지(작업대 y),
    아니면 큰지(옆 카메라 v). 왼쪽은 작업대 x가 작은 쪽, 옆 카메라 u가 작은 쪽."""
    pts = np.asarray(pts, float)
    by = pts[np.argsort(pts[:, 1])]
    near, far = (by[:2], by[2:]) if near_is_low else (by[2:], by[:2])
    nl, nr = near[np.argsort(near[:, 0])]
    fl, fr = far[np.argsort(far[:, 0])]
    return np.array([nl, nr, fr, fl])


def camera_from_plane_h(Hm, size):
    """작업판(z=0, m) -> 화소 호모그래피와 정사각 화소·영상 가운데 주점 가정으로 K, R, t, P."""
    cx, cy = size[0] / 2, size[1] / 2
    T = np.array([[1, 0, -cx], [0, 1, -cy], [0, 0, 1.0]])
    Hc = T @ Hm
    h1, h2 = Hc[:, 0], Hc[:, 1]
    # h1^T w h2 = 0, h1^T w h1 = h2^T w h2, w = diag(1/f^2, 1/f^2, 1)
    a = np.array([h1[0] * h2[0] + h1[1] * h2[1], (h1[0] ** 2 + h1[1] ** 2) - (h2[0] ** 2 + h2[1] ** 2)])
    b = -np.array([h1[2] * h2[2], h1[2] ** 2 - h2[2] ** 2])
    inv_f2 = float(a @ b / (a @ a))
    f = 1 / math.sqrt(inv_f2) if inv_f2 > 0 else float('nan')
    K = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1.0]])
    B = np.linalg.solve(K, Hm)
    lam = 1 / np.linalg.norm(B[:, 0])
    if (lam * B[2, 2]) < 0:            # 카메라 앞(z>0)에 작업판이 오게
        lam = -lam
    r1, r2, t = lam * B[:, 0], lam * B[:, 1], lam * B[:, 2]
    R = np.c_[r1, r2, np.cross(r1, r2)]
    U, _, Vt = np.linalg.svd(R)
    R = U @ Vt
    P = K @ np.c_[R, t]
    return K, R, t, P / P[2, 3]


def fit_side_towel(ds, H_top, log):
    """에피소드 첫 프레임의 수건 네 꼭짓점: 위 카메라로 mm, 옆 카메라로 화소 -> 작업판 호모그래피 -> 카메라."""
    import cv2
    eps = ds.meta.episodes
    mm, px = [], []
    for e in range(ds.meta.total_episodes):
        item = ds[int(eps['dataset_from_index'][e])]
        top = cv2.cvtColor(frame_rgb(item, 'top'), cv2.COLOR_RGB2BGR)
        side = cv2.cvtColor(frame_rgb(item, 'side'), cv2.COLOR_RGB2BGR)
        g = rt.cloth_geometry(top, H_top)
        q = quad_px(rt.cloth_mask(side))
        if g is None or q is None:
            continue
        box = cv2.boxPoints(((g['center'][0], g['center'][1]), (g['width'], g['depth']), g['angle']))
        mm.append(order_corners(box, True))
        px.append(order_corners(q, False))
    if len(mm) < 4:
        return None
    mm, px = np.concatenate(mm), np.concatenate(px)
    Hm, inl = cv2.findHomography(mm / 1000.0, px, cv2.RANSAC, 8.0)
    inl = inl.ravel().astype(bool)
    proj = cv2.perspectiveTransform((mm / 1000.0).reshape(-1, 1, 2), Hm).reshape(-1, 2)
    res = np.linalg.norm(proj - px, axis=1)[inl]
    K, R, t, P = camera_from_plane_h(Hm, (640, 480))
    log(f'  옆 카메라(수건 꼭짓점): {int(inl.sum())}/{len(mm)}점, 잔차 평균 {res.mean():.1f} px, f {K[0, 0]:.0f}')
    return {'P': P.tolist(), 'H_mat_m_to_px': Hm.tolist(), 'points': int(inl.sum()), 'rejected': int((~inl).sum()),
            'residual_px_mean': float(res.mean()), 'residual_px_p90': float(np.percentile(res, 90)),
            'method': '에피소드 첫 프레임의 수건 네 꼭짓점(위 카메라 보정으로 mm, 옆 카메라 마스크의 사각형 꼭짓점으로 화소)으로 '
                      '작업판 호모그래피(RANSAC 8 px)를 맞추고, 정사각 화소·영상 가운데 주점을 가정해 초점과 자세를 풀었다. '
                      '높이 방향은 작업판 한 평면에서만 맞춘 값이라 위 카메라보다 덜 정확하다',
            'K': K.tolist(), 'R': R.tolist(), 't_m': t.tolist(), 'center_m': (-R.T @ t).tolist()}


def tracking(ds):
    """행동(리더 명령)과 상태(팔로워)의 관절별 지연(프레임)과 그 지연에서의 오차."""
    import pandas as pd
    files = sorted(__import__('glob').glob(os.path.join(ds.root, 'data', '*', '*.parquet')))
    df = pd.concat([pd.read_parquet(f) for f in files])
    st = np.stack(df[STATE_KEY].values)
    ac = np.stack(df[ACTION_KEY].values)
    ep = df['episode_index'].values
    out = {}
    for j, name in enumerate([f'{a}_{n}' for a in rt.ARMS for n in JOINTS]):
        best = None
        for lag in range(0, 8):
            errs = []
            for e in np.unique(ep):
                s, a = st[ep == e, j], ac[ep == e, j]
                if lag:
                    s, a = s[lag:], a[:-lag]
                errs.append(np.abs(s - a))
            m = float(np.mean(np.concatenate(errs)))
            if best is None or m < best[1]:
                best = (lag, m)
        out[name] = {'lag_frames': best[0], 'lag_s': best[0] / ds.fps,
                     'mean_abs_err_rad_at_lag': best[1], 'mean_abs_err_deg_at_lag': math.degrees(best[1])}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dataset', required=True)
    ap.add_argument('--calib', required=True, help='real_towel calib3d 의 calib.json(P, H, offset_m)')
    ap.add_argument('--rosbag', required=True, help='Cyclo 녹화 원본 폴더(robot.urdf, metadata)')
    ap.add_argument('--out', required=True)
    ap.add_argument('--dual-arm-config', help='관문 limits가 있는 configs/dual_arm.yaml')
    a = ap.parse_args(argv)

    import cv2
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    os.makedirs(os.path.join(a.out, 'cameras'), exist_ok=True)
    os.makedirs(os.path.join(a.out, 'robot'), exist_ok=True)
    os.makedirs(os.path.join(a.out, 'frames'), exist_ok=True)
    log = lambda m: print(m, flush=True)   # noqa: E731

    calib = json.load(open(a.calib))
    P_top, H_top = np.array(calib['P']), np.array(calib['H'])
    top = {'image_size_wh': [640, 480], 'P': calib['P'], 'H_px_to_mat_mm': calib['H'],
           'residual_px_mean': float(np.mean(calib['residual_px'])), 'points': calib['points'],
           'marker_offset_m': calib['offset_m'],
           'method': '손목 빨간 커넥터를 팔마다 8점 x (손끝 25 mm·기울기 70°, 110 mm·25°)에서 찍고 '
                     'P와 커넥터 오프셋을 함께 맞춤(real_towel.py calib3d, 2026-12-07)',
           **decompose(P_top)}
    json.dump(top, open(os.path.join(a.out, 'cameras', 'top.json'), 'w'), indent=1, ensure_ascii=False)
    log(f'위 카메라: 중심 {np.round(np.array(top["center_m"]) * 1000)} mm, fx {top["K"][0][0]:.0f}')

    # 팔 모델과 녹화 메타
    eps_dirs = sorted((d for d in os.listdir(a.rosbag) if d.isdigit()), key=int)
    shutil.copy(os.path.join(a.rosbag, eps_dirs[0], 'robot.urdf'), os.path.join(a.out, 'robot', 'omx_f.urdf'))
    shutil.copy(os.path.join(a.rosbag, eps_dirs[0], 'metadata.yaml'), os.path.join(a.out, 'robot', 'rosbag_metadata_ep0.yaml'))

    limits = None
    if a.dual_arm_config and os.path.exists(a.dual_arm_config):
        import yaml
        limits = yaml.safe_load(open(a.dual_arm_config))
    layout = {
        'units': '길이 mm(카메라 json은 m), 각도 rad',
        'frame': '원점: 두 팔로워 1번 관절 축 사이 가운데의 작업판 높이. x: 조작자가 보기에 오른쪽, y: 팔이 일하는 쪽(멀어지는 쪽), z: 위',
        'bases_mm': {'left': [-135.0, 0.0, 0.0], 'right': [135.0, 0.0, 0.0]},
        'base_yaw_deg': 90, 'base_yaw_note': '두 팔 모두 +y를 본다(configs/guard.yaml yaw 90)',
        'floor_mm': 0.0, 'floor_note': '베이스 바닥 = 매트 윗면. 바닥 충돌 방지는 팔로워 가장 낮은 점을 3 mm 위로 둔다',
        'mat': '어두운 회색 골 있는 카펫 매트, 가운데 x=0에 검은 띠(위 카메라 보정의 x=0과 겹침). 크기는 재지 않았다',
        'joint_names': JOINTS,
        'gate_limits_rad': None if limits is None else limits.get('limits'),
        'gate_max_step_rad_per_100Hz': None if limits is None else limits.get('max_step'),
        'motor_limit_note': '2번 관절 모터 Min Position Limit 830 = 약 -1.868 rad(-107°). 시연의 쉬는 자세가 여기 닿는다',
        'gripper_rad': {'open': 1.0, 'mechanical_closed': -0.106, 'empty_close_reading': -0.094,
                        'holding_terry_towel_reading': [-0.05, 0.03],
                        'note': '팔로워 gripper_joint_1. 빈손으로 닫으면 -0.094, 수건을 문 채 -0.05~+0.03에서 멈춘다(2026-12-07 시험)'},
        'grasp_findings': {
            'edge_pinch': '가장자리: 손끝 z 7 mm, 기울기 22°(먼 변) 또는 88°(가까운 변), -0.10까지 닫으면 들어 올림 유지',
            'middle_pinch': '납작한 가운데: z 7에서 닫는 동안 6 mm 올려야 집힘(한 팔 시험). z 5~7 그대로 닫으면 0.55~0.6에서 멈추고 들 때 놓침',
            'tip_sag': '손끝 FK는 명령보다 y 2~6 mm 짧고 z 3~5 mm 낮다',
        },
        'towel': {'size_mm': [300, 300], 'material': '흰 테리 수건, 한 모서리에 매단 고리', 'thickness_mm': None,
                  'mass_g': None, 'friction': None, 'note': '크기는 사용자 실측. 두께·무게·마찰은 재지 않았다'},
        'cameras': {'top': 'cameras/top.json', 'side': 'cameras/side.json', 'fps_recorded': 30, 'dataset_fps': 15,
                    'cyclo_inference_preprocessing': 'identity(640x480 원본 그대로)'},
    }
    json.dump(layout, open(os.path.join(a.out, 'layout.json'), 'w'), indent=1, ensure_ascii=False)

    ds = LeRobotDataset('local/omx_dual', root=a.dataset)
    log(f'데이터셋: {ds.meta.total_episodes} 에피소드, {ds.meta.total_frames} 프레임, {ds.fps} fps')

    # 에피소드마다 처음·끝 수건 (위 카메라)
    eps = ds.meta.episodes
    fields = ['episode', 'frames', 'seconds', 'init_cx_mm', 'init_cy_mm', 'init_angle_deg', 'init_width_mm',
              'init_depth_mm', 'init_near_mm', 'init_far_mm', 'end_cx_mm', 'end_cy_mm', 'end_angle_deg',
              'end_width_mm', 'end_depth_mm', 'end_fill', 'width_ratio', 'depth_ratio', 'two_folds_success']
    with open(os.path.join(a.out, 'episodes.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for e in range(ds.meta.total_episodes):
            lo, hi = int(eps['dataset_from_index'][e]), int(eps['dataset_to_index'][e])
            first = cv2.cvtColor(frame_rgb(ds[lo], 'top'), cv2.COLOR_RGB2BGR)
            last = cv2.cvtColor(frame_rgb(ds[hi - 1], 'top'), cv2.COLOR_RGB2BGR)
            cv2.imwrite(os.path.join(a.out, 'frames', f'ep{e:02d}_first_top.jpg'), first)
            cv2.imwrite(os.path.join(a.out, 'frames', f'ep{e:02d}_last_top.jpg'), last)
            g0, g1 = rt.cloth_geometry(first, H_top), rt.cloth_geometry(last, H_top)
            row = {'episode': e, 'frames': hi - lo, 'seconds': round((hi - lo) / ds.fps, 2)}
            if g0:
                row.update(init_cx_mm=round(g0['center'][0], 1), init_cy_mm=round(g0['center'][1], 1),
                           init_angle_deg=round(g0['angle'], 1), init_width_mm=round(g0['width'], 1),
                           init_depth_mm=round(g0['depth'], 1), init_near_mm=round(g0['near'], 1),
                           init_far_mm=round(g0['far'], 1))
            if g1:
                row.update(end_cx_mm=round(g1['center'][0], 1), end_cy_mm=round(g1['center'][1], 1),
                           end_angle_deg=round(g1['angle'], 1), end_width_mm=round(g1['width'], 1),
                           end_depth_mm=round(g1['depth'], 1))
            if g0 and g1:
                j = rt.judge(g0, g1)
                row.update(end_fill=j['fill'], width_ratio=j['width_ratio'], depth_ratio=j['depth_ratio'],
                           two_folds_success=j['success'])
            w.writerow(row)
            log(f'  에피소드 {e}: 처음 {"없음" if not g0 else rt.describe(g0)} / 끝 {"없음" if not g1 else rt.describe(g1)}')

    json.dump(tracking(ds), open(os.path.join(a.out, 'tracking.json'), 'w'), indent=1, ensure_ascii=False)
    log('명령 추종: tracking.json')

    side = fit_side_towel(ds, H_top, log)
    if side is None:
        side = {'status': '맞추지 못함: 수건 꼭짓점이 부족'}
    else:
        side['status'] = 'fitted'
        side['image_size_wh'] = [640, 480]
    json.dump(side, open(os.path.join(a.out, 'cameras', 'side.json'), 'w'), indent=1, ensure_ascii=False)
    log(f'옆 카메라: {side.get("status")}, 점 {side.get("points")}, 잔차 평균 {side.get("residual_px_mean")}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
