"""Scripted half-fold demonstrations recorded as an omx_dual LeRobot dataset.

Workers simulate trials in parallel (one MuJoCo model each); the main process
writes the frames. Like PLAN.md 4단계 1번, failed demonstrations and those the
collision guard stopped are not kept (--keep-failed keeps them, marked in
meta_sim/episodes.jsonl).

    sim/run.sh demo --out sim/out/ds_t1 --episodes 30 --workers 10
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import os
import sys
import time

import numpy as np

TASK = 'Fold the towel in half: lay the far edge on the near edge (T1)'


def layout_name() -> str:
    from .scene import layout_name as name
    return name()


def placement_for(seed: int, spread_mm: float, spread_deg: float):
    from .env import TowelPlacement
    rng = np.random.default_rng(seed)
    dx, dy = rng.uniform(-spread_mm, spread_mm, 2)
    return TowelPlacement(float(dx), float(dy), float(rng.uniform(-spread_deg, spread_deg)))


def _worker(args):
    seed, spread_mm, spread_deg, cameras_file, params = args
    from .env import Cameras, TowelSim
    from .expert import HalfFoldExpert, expert_kwargs
    from .kin import arms_from_guard
    from .rollout import run_trial
    from .scene import SceneConfig
    cfg = SceneConfig(cameras_file=cameras_file)
    sim = _worker.sim = getattr(_worker, 'sim', None) or TowelSim(cfg)
    cams = _worker.cams = getattr(_worker, 'cams', None) or Cameras(sim)
    kin = arms_from_guard(cfg.guard_file)
    rng = np.random.default_rng(seed + 100000)
    place = placement_for(seed, spread_mm, spread_deg)
    sim.reset(place)
    v = sim.towel_vertices()
    corners = {k: v[i] for k, i in sim.corner_ids.items()}
    try:
        expert = HalfFoldExpert(kin, corners, rng, speed=float(rng.uniform(0.9, 1.1)),
                                pitch=float(rng.uniform(52, 58)), jitter_mm=2.0, **expert_kwargs(params))
    except ValueError as e:
        return seed, place, {'half_fold': 'fail', 'fail_reason': str(e)}, None
    states, actions = [], []
    images_by_cam = {n: [] for n in cfg.cameras}

    def on_frame(s, images):
        states.append(s.follower_q().astype(np.float32))
        actions.append(np.asarray(s.last_command, np.float32))
        for n, img in images.items():
            images_by_cam[n].append(img)

    result = run_trial(sim, lambda t, s: expert(t), expert.duration + 0.4, cams=cams,
                       on_frame=on_frame)
    frames = {'state': np.array(states), 'action': np.array(actions),
              'images': {n: np.array(v) for n, v in images_by_cam.items()}}
    return seed, place, result, frames


def main(argv=None):
    from dataclasses import asdict

    from .record import open_dataset
    from .scene import DEFAULT_LAYOUT_NAME, SceneConfig, default_cameras_file

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True, help='dataset folder (created, or appended to)')
    ap.add_argument('--episodes', type=int, default=30, help='kept episodes to collect')
    ap.add_argument('--max-trials', type=int, default=0, help='stop after this many trials (default 6 x episodes)')
    ap.add_argument('--workers', type=int, default=max(1, min(12, (os.cpu_count() or 2) - 2)))
    ap.add_argument('--seed', type=int, default=0, help='first trial seed (trial i uses seed + i)')
    ap.add_argument('--spread-mm', type=float, default=10.0, help='towel shift range, +- mm in x and y')
    ap.add_argument('--spread-deg', type=float, default=4.0, help='towel turn range, +- degrees')
    ap.add_argument('--cameras', default=default_cameras_file(),
                    help='camera file: position, angle, image size, fps (default sim/cameras.yaml)')
    ap.add_argument('--keep-failed', action='store_true')
    ap.add_argument('--expert-params', default=None,
                    help='JSON of scripted-demo place numbers (best.json of ./omx sim rl1); default: hand-tuned')
    a = ap.parse_args(argv)
    from .expert import load_params
    params = load_params(a.expert_params)

    max_trials = a.max_trials or 6 * a.episodes
    old = os.path.join(a.out, 'meta_sim', 'demo_summary.json')
    if os.path.isfile(old):          # appending: same work-table layout only
        with open(old, encoding='utf-8') as f:
            was = json.load(f).get('layout', DEFAULT_LAYOUT_NAME)
        if was != layout_name():
            raise SystemExit(f'{a.out}는 다른 배치("{was}")로 모은 데이터셋입니다. 지금 "{layout_name()}".')
    ds = open_dataset(a.out, SceneConfig(cameras_file=os.path.abspath(a.cameras), mesh_dir=None))
    meta_dir = os.path.join(a.out, 'meta_sim')
    os.makedirs(meta_dir, exist_ok=True)
    log = open(os.path.join(meta_dir, 'episodes.jsonl'), 'a', encoding='utf-8')
    trials_log = open(os.path.join(meta_dir, 'trials.jsonl'), 'a', encoding='utf-8')
    kept = tried = passed = 0
    t0 = time.time()
    if params is not None:
        with open(os.path.join(meta_dir, 'expert_params.json'), 'w', encoding='utf-8') as f:
            json.dump({'params': params, 'source': os.path.abspath(a.expert_params)}, f, indent=2)
    jobs = ((a.seed + i, a.spread_mm, a.spread_deg, os.path.abspath(a.cameras), params) for i in range(max_trials))
    with mp.get_context('spawn').Pool(a.workers) as pool:
        for seed, place, result, frames in pool.imap_unordered(_worker, jobs):
            tried += 1
            ok = result.get('half_fold') == 'pass'
            passed += ok
            trials_log.write(json.dumps({'seed': seed, 'placement': asdict(place), **result}, default=float) + '\n')
            trials_log.flush()
            keep = frames is not None and (ok or a.keep_failed) and result.get('guard_stops', 0) == 0
            status = 'pass' if ok else f"fail({result.get('fail_reason', 'corners')})"
            print(f'[{tried}/{max_trials}] seed {seed}: {status} 왼 {result.get("edge_err_left_mm")} mm, '
                  f'오른 {result.get("edge_err_right_mm")} mm' + ('  → 저장' if keep else ''), flush=True)
            if keep:
                n = len(frames['state'])
                for i in range(n):
                    ds.add_frame({'observation.state': frames['state'][i], 'action': frames['action'][i],
                                  **{f'observation.images.{n}': v[i] for n, v in frames['images'].items()},
                                  'task': TASK})
                index = ds.meta.total_episodes
                ds.save_episode()
                log.write(json.dumps({'episode_index': index, 'seed': seed, 'placement': asdict(place),
                                      'source': 'scripted', **result}, default=float) + '\n')
                log.flush()
                kept += 1
                if kept >= a.episodes:
                    pool.terminate()
                    break
    ds.finalize()
    elapsed = time.time() - t0
    summary = {'kept': kept, 'trials': tried, 'expert_pass': passed,
               'expert_pass_rate': round(passed / max(1, tried), 3), 'wall_s': round(elapsed, 1),
               'workers': a.workers, 'layout': layout_name()}
    with open(os.path.join(meta_dir, 'demo_summary.json'), 'w', encoding='utf-8') as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, ensure_ascii=False))
    return 0 if kept >= a.episodes else 1


if __name__ == '__main__':
    sys.exit(main())
