#!/usr/bin/env python3
"""real_towel.py --record 로 남긴 에피소드 폴더들을 omx_dual LeRobot 데이터셋으로 바꾼다.

영상은 카메라 원본 크기 그대로 RGB로 넣는다. Cyclo의 ACT 추론은 영상을 줄이지 않고
(configs/inference_inputs/act.yaml: preprocessing identity) 카메라 원본을 그대로 넣기 때문이다.

    python real_dataset.py --episodes <녹화 폴더> --root <데이터셋 폴더> [--only-success]
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from omx_lerobot import ACTION_KEY, IMAGE_KEYS, STATE_KEY, TASKS, dual_feature_names  # noqa: E402

FPS = 15


def episodes(src: str, only_success: bool) -> list[tuple[str, dict]]:
    out = []
    for name in sorted(os.listdir(src)):
        d = os.path.join(src, name)
        info_path = os.path.join(d, 'info.json')
        if not name.startswith('ep_') or not os.path.exists(info_path):
            continue
        info = json.load(open(info_path))
        if info.get('discard'):
            continue
        if only_success and not info.get('judge', {}).get('success'):
            continue
        out.append((d, info))
    return out


def load_rgb(path: str) -> np.ndarray:
    from PIL import Image
    return np.asarray(Image.open(path).convert('RGB'))


def build(src: str, root: str, task: str, only_success: bool, overwrite: bool) -> None:
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    eps = episodes(src, only_success)
    if not eps:
        raise SystemExit(f'{src}에 쓸 에피소드가 없습니다')
    if os.path.exists(root):
        if not overwrite:
            raise SystemExit(f'{root}가 이미 있습니다. --overwrite로 지우고 다시 만든다.')
        shutil.rmtree(root)
    first = eps[0][0]
    h, w = load_rgb(os.path.join(first, 'top', '000000.jpg')).shape[:2]
    names = dual_feature_names()
    features = {
        STATE_KEY: {'dtype': 'float32', 'shape': (len(names),), 'names': names},
        ACTION_KEY: {'dtype': 'float32', 'shape': (len(names),), 'names': names},
    }
    for key in IMAGE_KEYS.values():
        features[key] = {'dtype': 'video', 'shape': (h, w, 3), 'names': ['height', 'width', 'channels']}
    ds = LeRobotDataset.create(repo_id='local/omx_dual_towel_real', fps=FPS, root=root, robot_type='omx_dual',
                               features=features, use_videos=True, image_writer_threads=4)
    for i, (d, info) in enumerate(eps):
        z = np.load(os.path.join(d, 'data.npz'))
        state, action = z['state'].astype(np.float32), z['action'].astype(np.float32)
        for k in range(len(state)):
            frame = {STATE_KEY: state[k], ACTION_KEY: action[k], 'task': TASKS[task]}
            for cam, key in IMAGE_KEYS.items():
                frame[key] = load_rgb(os.path.join(d, cam, f'{k:06d}.jpg'))
            ds.add_frame(frame)
        ds.save_episode()
        ok = info.get('judge', {}).get('success')
        print(f'에피소드 {i + 1}/{len(eps)} {os.path.basename(d)}: {len(state)}프레임, 성공 {ok}', flush=True)
    ds.finalize()
    print(f'완료: {root} ({len(eps)} 에피소드, 영상 {w}x{h})')


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--episodes', required=True, help='real_towel.py --record 폴더')
    ap.add_argument('--root', required=True, help='만들 데이터셋 폴더')
    ap.add_argument('--task', choices=sorted(TASKS), default='T1')
    ap.add_argument('--only-success', action='store_true')
    ap.add_argument('--overwrite', action='store_true')
    a = ap.parse_args(argv)
    build(a.episodes, a.root, a.task, a.only_success, a.overwrite)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
