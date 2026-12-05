"""Write simulated episodes as a LeRobot v3.0 dataset shaped like the omx_dual recordings.

Same features as the Cyclo omx_dual conversion (SPEC-300 3, 4.2):

    observation.state         12 follower joint positions   left_joint1 ... right_gripper_joint_1
    action                    12 leader targets (what the followers were commanded)
    observation.images.top    top camera  (H, W, 3)
    observation.images.side   side camera (H, W, 3)

at FPS frames per second, robot_type omx_dual. So `lerobot-train` runs on it the
way it runs on a converted real recording. Per-episode simulation facts (towel
placement, collision guard events, half-fold result) go to meta_sim/episodes.jsonl
next to the dataset, not into it.
"""
from __future__ import annotations

import json
import os
from dataclasses import asdict

import numpy as np

from .env import Cameras, TowelSim
from dual_arm import DUAL_JOINTS, ROBOT_TYPE  # noqa: E402

def features(cameras: dict) -> dict:
    """cameras: {name: CameraSpec} (sim/cameras.yaml)."""
    f = {
        'observation.state': {'dtype': 'float32', 'shape': (12,), 'names': list(DUAL_JOINTS)},
        'action': {'dtype': 'float32', 'shape': (12,), 'names': list(DUAL_JOINTS)},
    }
    for cam in cameras:
        f[f'observation.images.{cam}'] = {'dtype': 'video', 'shape': (cameras[cam].height, cameras[cam].width, 3),
                                          'names': ['height', 'width', 'channels']}
    return f


def open_dataset(root: str, cfg, repo_id: str = 'local/omx_dual_sim'):
    """Create or resume the dataset with the camera file of cfg (SceneConfig).

    The camera file is copied to meta_sim/cameras.yaml; appending with other camera
    values is refused, since the images would not match.
    """
    import shutil
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    want = features(cfg.cameras)
    if os.path.isfile(os.path.join(root, 'meta', 'info.json')):
        ds = LeRobotDataset.resume(repo_id, root=root)
        have = ds.meta.features
        if sorted(k for k in have if k.startswith('observation.images.')) != sorted(
                k for k in want if k.startswith('observation.images.')):
            raise ValueError(f'{root}: the dataset has other cameras than the camera file')
        for k, v in want.items():
            if k.startswith('observation.images.') and tuple(have[k]['shape']) != tuple(v['shape']):
                raise ValueError(f'{root}: {k} is {tuple(have[k]["shape"])}, the camera file gives {v["shape"]}')
        if ds.meta.fps != cfg.fps:
            raise ValueError(f'{root}: dataset fps {ds.meta.fps}, the camera file gives {cfg.fps}')
        return ds
    ds = LeRobotDataset.create(repo_id, cfg.fps, want, root=root, robot_type=ROBOT_TYPE, use_videos=True)
    os.makedirs(os.path.join(root, 'meta_sim'), exist_ok=True)
    shutil.copyfile(cfg.cameras_file, os.path.join(root, 'meta_sim', 'cameras.yaml'))
    return ds


class EpisodeRecorder:
    """Call tick() after every control tick; frames are taken every 1/fps s of sim time."""

    def __init__(self, root: str, sim: TowelSim, task: str):
        self.root = root
        self.sim = sim
        self.task = task
        self.fps = sim.cfg.fps
        self.cams = Cameras(sim)
        self.ds = open_dataset(root, sim.cfg)
        self.active = False
        self.frames = 0
        self.next_t = 0.0
        self.extra = {}

    def start(self, **extra):
        self.active = True
        self.frames = 0
        self.next_t = self.sim.now
        self.events_from = len(self.sim.events)
        self.extra = extra
        self.tick()

    def tick(self):
        if not self.active or self.sim.now + 1e-9 < self.next_t:
            return
        frame = {
            'observation.state': self.sim.follower_q().astype(np.float32),
            'action': np.asarray(self.sim.last_command, np.float32),
            'task': self.task,
        }
        for cam in self.sim.cfg.cameras:
            frame[f'observation.images.{cam}'] = self.cams.grab(cam)
        self.ds.add_frame(frame)
        self.frames += 1
        self.next_t += 1.0 / self.fps

    def stop(self, save: bool = True, **result) -> str:
        if not self.active:
            return '녹화 중이 아닙니다.'
        self.active = False
        events = self.sim.events[self.events_from:]
        if not save or self.frames == 0:
            self.ds.clear_episode_buffer()
            return f'에피소드를 버렸습니다 ({self.frames} 프레임).'
        index = self.ds.meta.total_episodes
        self.ds.save_episode()
        meta_dir = os.path.join(self.root, 'meta_sim')
        os.makedirs(meta_dir, exist_ok=True)
        row = {'episode_index': index, 'frames': self.frames, 'fps': self.fps,
               'guard_events': [asdict(e) for e in events],
               'guard_stopped': any(e.kind == 'stop' for e in events), **self.extra, **result}
        with open(os.path.join(meta_dir, 'episodes.jsonl'), 'a', encoding='utf-8') as f:
            f.write(json.dumps(row, ensure_ascii=False, default=float) + '\n')
        return f'에피소드 {index} 저장 ({self.frames} 프레임, 충돌 방지 사건 {len(events)}건).'

    def close(self):
        if self.active:
            self.stop(save=False)
        self.ds.finalize()
        self.cams.close()
