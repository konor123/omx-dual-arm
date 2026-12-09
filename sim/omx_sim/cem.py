"""RL1: search the place numbers of the scripted half fold with the cross-entropy method.

The scripted demonstration (omx_sim.expert) has a few hand-tuned numbers for where and
how the hands lay the far edge down (PARAM_SPACE: overshoot and inward shift per arm,
opening height, slide-out length, extra place tilt). This searches them with the
half-fold judgement as the reward (docs/sim-training-report-2026-12-05.md 5.2 RL1):

    reward = -min(worse corner error, 100 mm) / 10  + 5 if the half fold passes
             - 3 if the towel is off the mat - 5 if the collision guard stopped
             = -12 when no feasible path exists for the placement

Each iteration samples `pop` parameter sets around the current mean (the mean itself is
one of them) and runs every set on the same `seeds` towel placements (common random
numbers: the sets differ only by their numbers). The best `elite` sets move the mean and
the spread. The demonstrations' own randomness (speed, grasp tilt, 2 mm jitter) is kept,
since the numbers are for collecting demonstrations. Placements: seeds 20000+ for the
search, 40000+ for the final check, never the demonstration (1000+) or evaluation
(50000+) seeds.

The state is saved after every iteration (state.json); running the same command again
resumes. At the end the default numbers and the final mean run on --val-seeds new
placements and best.json takes the better one.

    sim/run.sh rl1 --out sim/out/rl1 --iters 8 --pop 12 --seeds 6 --workers 8
    sim/run.sh demo --out sim/out/ds_rl1 --episodes 200 --seed 1000 --expert-params sim/out/rl1/best.json
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import os
import sys
import time

import numpy as np

from .expert import DEFAULT_PARAMS, PARAM_SPACE
from .scene import DEFAULT_LAYOUT_NAME, layout_name

SEARCH_SEED = 20000
VAL_SEED = 40000


def reward(r: dict) -> float:
    if r.get('stage') == 'expert_infeasible':
        return -12.0
    worse = max(r['edge_err_left_mm'], r['edge_err_right_mm'])
    out = -min(worse, 100.0) / 10.0
    out += 5.0 if r['half_fold'] == 'pass' else 0.0
    out -= 0.0 if r['on_mat'] else 3.0
    out -= 5.0 if r.get('guard_stops', 0) else 0.0
    return float(out)


def to_vec(params: dict) -> np.ndarray:
    return np.array([float(params[k]) for k in PARAM_SPACE])


def to_params(vec) -> dict:
    return {k: round(float(v), 2) for k, v in zip(PARAM_SPACE, vec)}


def bounds():
    lo = np.array([v[1] for v in PARAM_SPACE.values()])
    hi = np.array([v[2] for v in PARAM_SPACE.values()])
    return lo, hi


def cem_step(mean, std, samples, scores, elite: int, alpha: float, min_std):
    """New (mean, std) from the scored samples: the top `elite` pull the mean and spread (smoothed by alpha)."""
    order = np.argsort(scores)[::-1][:elite]
    e = np.asarray(samples)[order]
    new_mean = alpha * e.mean(axis=0) + (1 - alpha) * mean
    new_std = alpha * e.std(axis=0) + (1 - alpha) * std
    return new_mean, np.maximum(new_std, min_std)


def sample(rng, mean, std, n):
    lo, hi = bounds()
    return np.clip(mean + rng.standard_normal((n, len(mean))) * std, lo, hi)


def run_expert(sim, kin, seed: int, params: dict | None, stop_after_judged: float | None = 0.3,
               spread_mm=10.0, spread_deg=4.0, demo_noise=True):
    """One scripted half fold on placement `seed` (the randomness of omx_sim.demo), result dict."""
    from .demo import placement_for
    from .expert import HalfFoldExpert, expert_kwargs
    from .rollout import judge, run_trial
    rng = np.random.default_rng(seed + 100000)
    sim.reset(placement_for(seed, spread_mm, spread_deg))
    v = sim.towel_vertices()
    corners = {k: v[i] for k, i in sim.corner_ids.items()}
    noise = dict(speed=float(rng.uniform(0.9, 1.1)), pitch=float(rng.uniform(52, 58)), jitter_mm=2.0) if demo_noise else {}
    try:
        ex = HalfFoldExpert(kin, corners, rng, **noise, **expert_kwargs(params))
    except ValueError as e:
        return {**judge(sim), 'half_fold': 'fail', 'fail_reason': f'expert: {e}', 'stage': 'expert_infeasible',
                'guard_stops': 0}
    return run_trial(sim, lambda t, s: ex(t), ex.duration + 0.4, stop_after_judged=stop_after_judged)


def _worker(job):
    tag, params, seed = job
    from .env import TowelSim
    from .kin import arms_from_guard
    from .scene import SceneConfig
    if getattr(_worker, 'sim', None) is None:
        cfg = SceneConfig()
        _worker.sim, _worker.kin = TowelSim(cfg), arms_from_guard(cfg.guard_file)
    t = time.time()
    r = run_expert(_worker.sim, _worker.kin, seed, params)
    keep = ('half_fold', 'edge_err_left_mm', 'edge_err_right_mm', 'on_mat', 'stage', 'guard_stops')
    return tag, seed, {k: r.get(k) for k in keep}, reward(r), round(time.time() - t, 1)


def run_jobs(pool, jobs, log):
    """jobs: (tag, params, seed). Returns {tag: [(seed, result, reward), ...]}."""
    out = {}
    for tag, seed, res, rew, wall in pool.imap_unordered(_worker, jobs):
        out.setdefault(tag, []).append((seed, res, rew))
        log.write(json.dumps({'tag': tag, 'seed': seed, 'reward': rew, 'wall_s': wall, **res}) + '\n')
        log.flush()
    return out


def save_state(st: dict, path: str):
    """Write to a temporary file, then rename: a power cut never leaves a half-written state."""
    with open(path + '.tmp', 'w', encoding='utf-8') as f:
        json.dump(st, f, indent=1)
    os.replace(path + '.tmp', path)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--iters', type=int, default=8)
    ap.add_argument('--pop', type=int, default=12, help='parameter sets per iteration (the mean is one)')
    ap.add_argument('--elite', type=int, default=3)
    ap.add_argument('--seeds', type=int, default=6, help='towel placements per set and iteration')
    ap.add_argument('--alpha', type=float, default=0.7, help='smoothing of the mean and spread updates')
    ap.add_argument('--init-std', type=float, default=0.2, help='initial spread, share of each search range')
    ap.add_argument('--val-seeds', type=int, default=24, help='placements of the final check (default vs found)')
    ap.add_argument('--workers', type=int, default=max(1, min(12, (os.cpu_count() or 2))))
    ap.add_argument('--rng', type=int, default=0)
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    state_path = os.path.join(a.out, 'state.json')
    lo, hi = bounds()
    min_std = (hi - lo) * 0.02
    if os.path.isfile(state_path):
        with open(state_path, encoding='utf-8') as f:
            st = json.load(f)
        was = st.get('layout', DEFAULT_LAYOUT_NAME)
        if was != layout_name():
            raise SystemExit(f'{state_path}는 다른 배치("{was}")의 탐색입니다. 지금 "{layout_name()}".')
        print(f'이어서 합니다: {st["iter"]}회 끝난 상태', flush=True)
    else:
        st = {'iter': 0, 'mean': to_vec(DEFAULT_PARAMS).tolist(), 'std': ((hi - lo) * a.init_std).tolist(),
              'history': [], 'names': list(PARAM_SPACE), 'args': vars(a), 'layout': layout_name()}
    log = open(os.path.join(a.out, 'trials.jsonl'), 'a', encoding='utf-8')
    t0 = time.time()
    with mp.get_context('spawn').Pool(a.workers) as pool:
        while st['iter'] < a.iters:
            it = st['iter']
            rng = np.random.default_rng([a.rng, it])
            mean, std = np.array(st['mean']), np.array(st['std'])
            cands = np.vstack([mean[None], sample(rng, mean, std, a.pop - 1)])
            seeds = [SEARCH_SEED + it * a.seeds + k for k in range(a.seeds)]
            jobs = [(f'it{it}_c{c}', to_params(x), s) for c, x in enumerate(cands) for s in seeds]
            t = time.time()
            res = run_jobs(pool, jobs, log)
            scores = np.array([np.mean([r[2] for r in res[f'it{it}_c{c}']]) for c in range(len(cands))])
            passes = [sum(r[1]['half_fold'] == 'pass' for r in res[f'it{it}_c{c}']) for c in range(len(cands))]
            new_mean, new_std = cem_step(mean, std, cands, scores, a.elite, a.alpha, min_std)
            best = int(np.argmax(scores))
            st['history'].append({'iter': it, 'seeds': seeds, 'mean_score': round(float(scores[0]), 3),
                                  'mean_pass': passes[0], 'best_score': round(float(scores[best]), 3),
                                  'best_pass': passes[best], 'best_params': to_params(cands[best]),
                                  'scores': [round(float(x), 3) for x in scores], 'passes': passes,
                                  'mean': to_params(mean), 'wall_s': round(time.time() - t, 1)})
            st.update(iter=it + 1, mean=new_mean.tolist(), std=new_std.tolist())
            save_state(st, state_path)
            print(f'[{it + 1}/{a.iters}] 평균 매개변수 점수 {scores[0]:.2f} (통과 {passes[0]}/{a.seeds}), '
                  f'가장 좋은 후보 {scores[best]:.2f} (통과 {passes[best]}/{a.seeds}), {time.time() - t:.0f} s', flush=True)
            print('    다음 평균', to_params(new_mean), flush=True)
        if 'validation' not in st:
            seeds = [VAL_SEED + k for k in range(a.val_seeds)]
            found = to_params(st['mean'])
            res = run_jobs(pool, [(tag, p, s) for tag, p in (('default', dict(DEFAULT_PARAMS)), ('found', found))
                                  for s in seeds], log)
            val = {}
            for tag in ('default', 'found'):
                rows = sorted(res[tag])
                errs = [max(r[1]['edge_err_left_mm'], r[1]['edge_err_right_mm']) for r in rows]
                val[tag] = {'pass': sum(r[1]['half_fold'] == 'pass' for r in rows), 'n': len(rows),
                            'mean_reward': round(float(np.mean([r[2] for r in rows])), 3),
                            'median_worse_corner_mm': round(float(np.median(errs)), 1),
                            'infeasible': sum(r[1]['stage'] == 'expert_infeasible' for r in rows)}
            st['validation'] = {'seeds': [seeds[0], seeds[-1]], **val}
            save_state(st, state_path)
    v = st['validation']
    pick = 'found' if v['found']['mean_reward'] > v['default']['mean_reward'] else 'default'
    best = {'params': to_params(st['mean']) if pick == 'found' else dict(DEFAULT_PARAMS), 'picked': pick,
            'validation': v, 'iters': st['iter'], 'default_params': dict(DEFAULT_PARAMS)}
    with open(os.path.join(a.out, 'best.json'), 'w', encoding='utf-8') as f:
        json.dump(best, f, indent=2)
    print(json.dumps(best, ensure_ascii=False), flush=True)
    print(f'걸린 시간 {time.time() - t0:.0f} s', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
