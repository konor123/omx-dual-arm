"""Roll out a trained policy on the simulated followers and judge the half fold (T1).

Command path, as with `./omx start --no-leader` (SPEC-300 4.4):

    policy (fps of sim/cameras.yaml, 12 targets)
      -> gate: the policy gate's own checks from scripts/policy_gate.py with
         configs/dual_arm.yaml (or the example): joint range per arm (a step out of
         range is refused and the last target kept) and the per-joint step limit
         max_step at 100 Hz from the last passed target (first step: the measured pose)
      -> collision guard (Arbiter) -> followers

A collision guard stop ends the trial as a failure (PLAN.md 3.4). Towel placements
use seeds the demonstrations did not use. Writes trials.csv and summary.json.

    sim/run.sh eval --policy sim/out/act_t1/checkpoints/last/pretrained_model --trials 20
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import time
from dataclasses import asdict

import numpy as np

from . import REPO
from .demo import placement_for
from .scene import layout_name
from dual_arm import ARMS, JOINTS  # noqa: E402
import policy_gate  # noqa: E402

TRIAL_S = 20.0


def gate_config():
    real = os.path.join(REPO, 'configs', 'dual_arm.yaml')
    path = real if os.path.isfile(real) else os.path.join(REPO, 'configs', 'dual_arm.example.yaml')
    cfg = policy_gate.load_config(path)
    return path, policy_gate.normalize_joint_limits(cfg['limits']), policy_gate.normalize_max_step(cfg['max_step'])


class Gate:
    """The policy gate's range check and step clamp (pure functions of scripts/policy_gate.py)."""

    def __init__(self, limits, max_step, start_q):
        self.limits = limits
        self.max_step = max_step
        q = np.asarray(start_q, float)
        self.target = {'left': list(q[:6]), 'right': list(q[6:])}
        self.passed = {'left': list(q[:6]), 'right': list(q[6:])}
        self.refused = 0
        self.last_reason = ''

    def offer(self, q12):
        q12 = [float(v) for v in q12]
        parsed, reason = policy_gate.validate_step((tuple(JOINTS), q12[:6]), (tuple(JOINTS), q12[6:]), self.limits)
        if parsed is None:
            self.refused += 1
            self.last_reason = reason
            return False
        self.target = parsed
        return True

    def tick(self):
        """Next 100 Hz command, at most max_step from the last passed one."""
        self.passed = policy_gate.clamp_step(self.target, self.passed, self.max_step)
        return np.array(self.passed['left'] + self.passed['right'])


class PolicyRunner:

    def __init__(self, path, device=None, n_action_steps=None):
        import torch
        from lerobot.policies.act.modeling_act import ACTPolicy
        from lerobot.policies.factory import make_pre_post_processors
        self.torch = torch
        self.policy = ACTPolicy.from_pretrained(path)
        if device:
            self.policy.config.device = device
            self.policy.to(device)
        self.policy.eval()
        if n_action_steps:   # how many actions of a chunk run before the policy looks again
            if not 1 <= n_action_steps <= self.policy.config.chunk_size:
                raise SystemExit(f'--n-action-steps must be 1..{self.policy.config.chunk_size}')
            self.policy.config.n_action_steps = n_action_steps
        self.pre, self.post = make_pre_post_processors(self.policy.config, pretrained_path=path)

    def check_cameras(self, cameras):
        """Refuse a camera file whose names or image sizes differ from the ones the policy was trained on."""
        trained = [k[len('observation.images.'):] for k in self.policy.config.input_features
                   if k.startswith('observation.images.')]
        if sorted(trained) != sorted(cameras):
            raise SystemExit(f'카메라 구성이 다릅니다: 정책 {trained}, 카메라 설정 {list(cameras)}. '
                             '카메라 설정을 학습 때와 같게 하거나 다시 녹화·학습하세요.')
        for name, cam in cameras.items():
            ft = self.policy.config.input_features.get(f'observation.images.{name}')
            if ft is None:
                raise SystemExit(f'정책에 {name} 영상 입력이 없습니다.')
            if tuple(ft.shape) != (3, cam.height, cam.width):
                raise SystemExit(f'{name} 영상 크기가 다릅니다: 정책 {tuple(ft.shape)[1:]}, 카메라 설정 {(cam.height, cam.width)}. '
                                 '카메라 설정을 학습 때와 같게 하거나 다시 녹화·학습하세요.')

    def reset(self):
        self.policy.reset()

    def __call__(self, state, images, task):
        t = self.torch
        obs = {'observation.state': t.from_numpy(np.asarray(state, np.float32))[None], 'task': [task]}
        for cam, img in images.items():
            obs[f'observation.images.{cam}'] = t.from_numpy(img).permute(2, 0, 1).float().div(255.0)[None]
        with t.no_grad():
            action = self.post(self.policy.select_action(self.pre(obs)))
        return action[0].detach().cpu().numpy().astype(float)


def wilson(k, n, z=1.96):
    if n == 0:
        return (0.0, 0.0)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (round(max(0.0, c - h), 3), round(min(1.0, c + h), 3))


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--policy', help='pretrained_model folder of lerobot-train')
    ap.add_argument('--expert', action='store_true', help='run the scripted demonstration instead (reference)')
    ap.add_argument('--expert-params', default=None,
                    help='with --expert: JSON of place numbers (best.json of ./omx sim rl1); default hand-tuned')
    ap.add_argument('--residual', default=None,
                    help='with --policy: place-correction residual policy (policy.pt of ./omx sim rl2 train)')
    ap.add_argument('--residual-obs', choices=('truth', 'image'), default='truth',
                    help='what the residual sees: simulated corner positions, or estimated from the images')
    ap.add_argument('--vision', default=None, help='with --residual-obs image: vision.pt of ./omx sim rl2 vision')
    ap.add_argument('--trials', type=int, default=20)
    ap.add_argument('--seed', type=int, default=50000, help='placement seeds seed..seed+trials-1 (demos used 0..)')
    ap.add_argument('--spread-mm', type=float, default=10.0)
    ap.add_argument('--spread-deg', type=float, default=4.0)
    ap.add_argument('--out', required=True)
    ap.add_argument('--device', default=None)
    ap.add_argument('--videos', type=int, default=3, help='save top+side video of the first N trials')
    ap.add_argument('--cameras', default=None, help='camera file (default sim/cameras.yaml)')
    ap.add_argument('--n-action-steps', type=int, default=None,
                    help='actions of each predicted chunk to run before predicting again (default: as trained)')
    ap.add_argument('--workers', type=int, default=1,
                    help='trials in parallel (one simulation and policy per process); results do not change')
    return ap


def check_layout(dataset_root):
    """Refuse to judge a policy on another work-table layout than the one its demos were recorded in."""
    from .scene import DEFAULT_LAYOUT_NAME
    path = os.path.join(dataset_root or '', 'meta_sim', 'demo_summary.json')
    if not dataset_root or not os.path.isfile(path):
        return
    with open(path, encoding='utf-8') as f:
        trained = json.load(f).get('layout', DEFAULT_LAYOUT_NAME)   # datasets before 12-08: default layout
    if trained != layout_name():
        raise SystemExit(f'배치가 다릅니다: 학습 시연 "{trained}", 지금 "{layout_name()}". '
                         'OMX_SIM_LAYOUT을 학습 때와 같게 하세요.')


class _Context:
    """Simulation, cameras, policy and residual of one process."""

    def __init__(self, a):
        from .env import Cameras, TowelSim
        from .scene import SceneConfig
        self.a = a
        self.cfg = SceneConfig(cameras_file=os.path.abspath(a.cameras)) if a.cameras else SceneConfig()
        self.sim = TowelSim(self.cfg)
        self.cams = Cameras(self.sim)
        self.gate_path, self.limits, self.max_step = gate_config()
        self.runner = PolicyRunner(a.policy, a.device, a.n_action_steps) if a.policy else None
        self.residual = None
        if a.residual:
            from .kin import arms_from_guard
            from .residual import Residual, make_decider
            self.decide = make_decider(a.residual, a.residual_obs, a.vision, a.device)
            self.residual = Residual(arms_from_guard(self.cfg.guard_file), self.decide)
        if a.expert:
            from .expert import load_params
            self.expert_params = load_params(a.expert_params)

    def check(self):
        a, cfg = self.a, self.cfg
        if self.runner is None:
            return
        self.runner.check_cameras(cfg.cameras)
        info = os.path.join(a.policy, 'train_config.json')
        if os.path.isfile(info):
            with open(info, encoding='utf-8') as f:
                root = (json.load(f).get('dataset') or {}).get('root')
            meta = os.path.join(root or '', 'meta', 'info.json')
            if root and os.path.isfile(meta):
                with open(meta, encoding='utf-8') as f:
                    fps = json.load(f)['fps']
                if fps != cfg.fps:
                    raise SystemExit(f'학습 데이터 {fps} fps, 카메라 설정 {cfg.fps} fps. 같게 하세요.')
            check_layout(root)

    def trial(self, i):
        from .demo import TASK
        from .rollout import judge, run_trial
        a, sim, cams, runner = self.a, self.sim, self.cams, self.runner
        seed = a.seed + i
        place = placement_for(seed, a.spread_mm, a.spread_deg)
        sim.reset(place)
        frames = []
        extra = {}
        if runner is not None:
            runner.reset()
            gate = Gate(self.limits, self.max_step, sim.follower_q())
            res = self.residual
            if res is not None:
                res.reset()

            def on_frame(s, images):
                if i < a.videos:
                    frames.append(side_by_side(*images.values()))
                action = runner(s.follower_q(), images, TASK)
                if res is not None:
                    action = res(s, images, action)
                gate.offer(action)

            def leader_fn(t, s):
                return gate.tick()

            result = run_trial(sim, leader_fn, TRIAL_S, cams=cams, on_frame=on_frame, through_leader=False)
            result['gate_refused'] = gate.refused
            if res is not None:
                extra = {'residual_on_s': None if res.t_on is None else round(res.t_on, 2),
                         'residual_ik_fail': res.ik_fail,
                         **{f'residual_{k}_mm': round(float(v), 1) for k, v in zip(('lx', 'ly', 'rx', 'ry'), res.offset)}}
                if res.t_on is not None and self.decide.last_obs is not None:
                    err = (np.asarray(self.decide.last_obs) - res.obs) * 100.0
                    extra['obs_err_far_mm'] = round(float(np.abs(err[[0, 1, 3, 4]]).max()), 1)
                    extra['obs_err_tip_mm'] = round(float(np.abs(err[6:]).max()), 1)
        else:
            from .expert import HalfFoldExpert, expert_kwargs
            from .kin import arms_from_guard
            v = sim.towel_vertices()
            try:
                ex = HalfFoldExpert(arms_from_guard(sim.cfg.guard_file),
                                    {k: v[j] for k, j in sim.corner_ids.items()}, np.random.default_rng(seed),
                                    **expert_kwargs(self.expert_params))
            except ValueError as e:      # no feasible path for this towel placement: counted as a failure
                ex = None
                result = {**judge(sim), 'half_fold': 'fail', 'fail_reason': f'expert: {e}', 'sim_s': 0.0,
                          'wall_s': 0.0, 'guard_rejects': 0, 'guard_stops': 0, 'stage': 'expert_infeasible'}

            def on_frame(s, images):
                if i < a.videos:
                    frames.append(side_by_side(*images.values()))

            if ex is not None:
                result = run_trial(sim, lambda t, s: ex(t), TRIAL_S, cams=cams, on_frame=on_frame)
        row = {'trial': i + 1, 'seed': seed, **{f'towel_{k}': round(v, 1) for k, v in asdict(place).items()},
               **{k: v for k, v in result.items() if not isinstance(v, list)}, **extra}
        if frames:
            save_video(os.path.join(a.out, f'trial_{i + 1:02d}.mp4'), frames, self.cfg.fps)
        return row


_CTX = None


def _worker(job):
    global _CTX
    a_dict, i = job
    if _CTX is None:
        _CTX = _Context(argparse.Namespace(**a_dict))
    return _CTX.trial(i)


def _print_row(row, n):
    print(f"[{row['trial']}/{n}] {row['half_fold']} 왼 {row['edge_err_left_mm']} mm 오른 {row['edge_err_right_mm']} mm "
          f"단계 {row.get('stage')} 겹침 {row['far_over_near']} 거부 {row.get('gate_refused', 0)} "
          f"충돌방지 {row['guard_rejects']}/{row['guard_stops']} ({row['wall_s']} s)", flush=True)


def main(argv=None):
    ap = build_parser()
    a = ap.parse_args(argv)
    if not a.expert and not a.policy:
        ap.error('--policy or --expert')
    if a.residual and not a.policy:
        ap.error('--residual needs --policy')
    if a.residual_obs == 'image' and not a.vision:
        ap.error('--residual-obs image needs --vision')
    os.makedirs(a.out, exist_ok=True)
    ctx = _Context(a)
    ctx.check()
    gate_path = ctx.gate_path
    n_steps = ctx.runner.policy.config.n_action_steps if ctx.runner else None
    if a.workers > 1:
        ctx.cams.close()
        del ctx
        import multiprocessing as mp
        rows = []
        with mp.get_context('spawn').Pool(a.workers) as pool:
            for row in pool.imap_unordered(_worker, [(vars(a), i) for i in range(a.trials)]):
                rows.append(row)
                _print_row(row, a.trials)
        rows.sort(key=lambda r: r['trial'])
    else:
        rows = []
        for i in range(a.trials):
            rows.append(ctx.trial(i))
            _print_row(rows[-1], a.trials)
        ctx.cams.close()
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(os.path.join(a.out, 'trials.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    k = sum(r['half_fold'] == 'pass' for r in rows)
    errs = [max(r['edge_err_left_mm'], r['edge_err_right_mm']) for r in rows]
    summary = {
        'source': 'expert' if a.expert else a.policy,
        'n_action_steps': n_steps, 'trials': len(rows), 'half_fold_pass': k,
        'pass_rate': round(k / max(1, len(rows)), 3), 'wilson95': wilson(k, len(rows)),
        'median_worse_corner_mm': round(float(np.median(errs)), 1),
        'median_far_over_near': round(float(np.median([r['far_over_near'] for r in rows])), 3),
        'released': sum(r.get('fail_reason') != 'not_released' for r in rows),
        'guard_stops': sum(r['guard_stops'] > 0 for r in rows),
        'stages': {k: sum(r.get('stage') == k for r in rows) for k in dict.fromkeys(r.get('stage') for r in rows)},
        'gate_config': os.path.relpath(gate_path, REPO), 'seeds': [a.seed, a.seed + a.trials - 1],
        'criterion': 'SPEC-400 half_fold: both moved corners within 15 mm, first frame grippers open and 50 mm away',
        'layout': layout_name(),
    }
    if a.expert_params:
        summary['expert_params'] = os.path.abspath(a.expert_params)
    if a.residual:
        summary.update(residual=os.path.abspath(a.residual), residual_obs=a.residual_obs,
                       residual_triggered=sum(r.get('residual_on_s') is not None for r in rows))
    with open(os.path.join(a.out, 'summary.json'), 'w', encoding='utf-8') as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)
    print(json.dumps(summary, ensure_ascii=False))
    return 0


def side_by_side(*imgs):
    h = max(x.shape[0] for x in imgs)
    pad = [np.pad(x, ((0, h - x.shape[0]), (0, 0), (0, 0))) for x in imgs]
    return np.concatenate(pad, axis=1)


def save_video(path, frames, fps):
    import av
    with av.open(path, 'w') as out:
        stream = out.add_stream('libx264' if 'libx264' in av.codecs_available else 'mpeg4', rate=fps)
        h, w = frames[0].shape[:2]
        stream.width, stream.height, stream.pix_fmt = w, h, 'yuv420p'
        for img in frames:
            for packet in stream.encode(av.VideoFrame.from_ndarray(img, format='rgb24')):
                out.mux(packet)
        for packet in stream.encode():
            out.mux(packet)


if __name__ == '__main__':
    sys.exit(main())
