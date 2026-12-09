"""RL2: a small residual policy that corrects where ACT lays the far edge down.

ACT runs unchanged. When both hands have grasped (grippers opened, then closed) and
come within TRIGGER_Y_M of the operator, the residual policy looks once and picks a
fingertip x-y offset per arm (4 numbers, at most OFFSET_MAX_MM each). From then on every
ACT target is moved by that offset (fingertip moved in the table plane through the
inverse kinematics of omx_sim.kin, same tilt, wrist and gripper), faded in over RAMP_S.
The moved targets then take the usual path: policy gate checks -> collision guard ->
followers (docs/sim-training-report-2026-12-05.md 5.2 RL2, 5.4).

Observation (OBS_DIM, in units of 100 mm): far corner minus near corner per side (x, y, z)
and fingertip minus near corner per side (x, y), at the trigger frame. `truth` reads them
from the simulated towel; `image` estimates them from the two top-view images with a
small network trained on simulation frames (`rl2 vision`), as a real arm would have to.

Learning: one decision per trial, so this is a one-step (contextual bandit) problem.
The path up to the decision does not depend on the residual, so each training placement
runs ACT once up to the trigger, saves the simulation there (TowelSim.snapshot) and runs
several endings with different sampled offsets, plus the zero offset (ACT alone) and the
policy's mean offset for the log. The policy is a Gaussian MLP; its update is a clipped
policy gradient (PPO-clip) with the reward of each ending minus the mean of the endings
from the same placement (a group baseline as in GRPO) - no critic, no discounting.
Reward: omx_sim.cem.reward (worse corner error, pass, off the mat, guard stop).

The state is saved after every iteration (ckpt.pt); running the same command resumes.

    sim/run.sh rl2 train --policy sim/out/act_tv2_b32/checkpoints/030000/pretrained_model --out sim/out/rl2
    sim/run.sh rl2 vision --data sim/out/rl2/vision --out sim/out/rl2/vision.pt
    sim/run.sh eval --policy ... --residual sim/out/rl2/policy.pt [--residual-obs image] --out ...
"""
from __future__ import annotations

import argparse
import copy
import glob
import json
import multiprocessing as mp
import os
import sys
import time

import numpy as np

from . import fold_check
from .scene import DEFAULT_LAYOUT_NAME, layout_name

OFFSET_MAX_MM = 30.0
TRIGGER_Y_M = 0.22      # both fingertips nearer the operator than this (y, m) after grasping
RAMP_S = 0.6
OBS_DIM = 10
ACT_DIM = 4
TRAIN_SEED = 30000      # placements of the training (demos 1000+, RL1 20000+/40000+, evaluation 50000+)
TRIAL_S = 20.0
VISION_FRAMES = 8       # frames up to and with the trigger frame kept for the image estimator
OBS_NAMES = ('far_near_left_x', 'far_near_left_y', 'far_near_left_z', 'far_near_right_x', 'far_near_right_y',
             'far_near_right_z', 'tip_near_left_x', 'tip_near_left_y', 'tip_near_right_x', 'tip_near_right_y')


# ---------------------------------------------------------------- observation and action

def truth_obs(sim) -> np.ndarray:
    v = sim.towel_vertices()
    c = sim.corner_ids
    nl, nr, fl, fr = (v[c[k]] for k in ('near_left', 'near_right', 'far_left', 'far_right'))
    tl, tr = sim.tcp('left'), sim.tcp('right')
    return (np.concatenate([fl - nl, fr - nr, (tl - nl)[:2], (tr - nr)[:2]]) * 10.0).astype(np.float32)


def offset_mm(u) -> np.ndarray:
    """Squash the Gaussian sample to the offset limit."""
    return OFFSET_MAX_MM * np.tanh(np.asarray(u, float))


def apply_offset(kin, q12, off_mm):
    """q12 with each fingertip moved by (dx, dy) mm in the table plane; returns (q12, IK failures)."""
    out = np.array(q12, float)
    fails = 0
    for k, arm in enumerate(('left', 'right')):
        d = np.asarray(off_mm[2 * k:2 * k + 2], float)
        if not np.any(d):
            continue
        q = out[6 * k:6 * k + 6].copy()
        p = kin[arm].point(q)
        pitch = kin[arm].pitch(q)
        sol = None
        # Same tilt first; near the operator the arm may need a steeper one (as the scripted demo)
        for extra in (0.0, 2.5, 5.0, 7.5, 10.0, 12.5, 15.0):
            sol = kin[arm].solve((p[0] + d[0] / 1000, p[1] + d[1] / 1000, p[2]), pitch + extra,
                                 joint5=q[4], gripper=q[5], near=q)
            if sol is not None:
                break
        if sol is None:      # out of reach with the offset: keep ACT's target for this arm
            fails += 1
            continue
        out[6 * k:6 * k + 6] = sol
    return out, fails


class Residual:
    """Wraps the 12 targets of the policy at each frame: unchanged until the trigger, then offset.

    decide(sim, images) -> 4 offsets (mm), called once at the trigger frame. With decide=None
    the offset stays zero and `t_on` marks the trigger (training sets `offset` itself).
    """

    def __init__(self, kin, decide=None, trigger_y=TRIGGER_Y_M, ramp_s=RAMP_S):
        self.kin, self.decide, self.trigger_y, self.ramp_s = kin, decide, trigger_y, ramp_s
        self.reset()

    def reset(self):
        self.phase = 0
        self.t_on = None
        self.offset = np.zeros(ACT_DIM)
        self.obs = None
        self.ik_fail = 0

    def state(self) -> dict:
        return copy.deepcopy({k: v for k, v in self.__dict__.items() if k not in ('kin', 'decide')})

    def set_state(self, st: dict):
        self.__dict__.update(copy.deepcopy(st))

    def __call__(self, sim, images, action):
        g = sim.follower_q()[[5, 11]]
        if self.phase == 0 and np.all(g >= fold_check.GRIPPER_OPEN):
            self.phase = 1
        elif self.phase == 1 and np.all(g < fold_check.GRIPPER_OPEN):
            self.phase = 2
        if self.t_on is None:
            if self.phase == 2 and max(sim.tcp('left')[1], sim.tcp('right')[1]) < self.trigger_y:
                self.t_on = sim.now
                self.obs = truth_obs(sim)
                if self.decide is not None:
                    self.offset = np.clip(np.asarray(self.decide(sim, images), float), -OFFSET_MAX_MM, OFFSET_MAX_MM)
            return action
        w = min(1.0, (sim.now - self.t_on) / self.ramp_s)
        out, fails = apply_offset(self.kin, action, w * self.offset)
        self.ik_fail += fails
        return out


# ---------------------------------------------------------------- policy

def make_net(hidden=64):
    import torch
    from torch import nn

    class GaussianMLP(nn.Module):
        def __init__(self):
            super().__init__()
            self.body = nn.Sequential(nn.Linear(OBS_DIM, hidden), nn.Tanh(), nn.Linear(hidden, hidden), nn.Tanh(),
                                      nn.Linear(hidden, ACT_DIM))
            nn.init.zeros_(self.body[-1].weight)    # start at the zero offset (ACT alone)
            nn.init.zeros_(self.body[-1].bias)
            self.log_std = nn.Parameter(torch.full((ACT_DIM,), float(np.log(0.5))))

        def forward(self, obs):
            return self.body(obs)

        def log_prob(self, obs, u):
            mu = self(obs)
            return (-0.5 * ((u - mu) / self.log_std.exp()) ** 2 - self.log_std - 0.5 * np.log(2 * np.pi)).sum(-1)

    return GaussianMLP()


class NumpyPolicy:
    """The MLP's forward pass in numpy, for the simulation workers and the evaluation."""

    def __init__(self, weights: dict):
        self.w = {k: np.asarray(v, np.float64) for k, v in weights.items()}

    @classmethod
    def from_net(cls, net):
        return cls({k: v.detach().cpu().numpy() for k, v in net.state_dict().items()})

    @classmethod
    def load(cls, path):
        import torch
        ck = torch.load(path, map_location='cpu', weights_only=False)
        return cls({k: v.numpy() for k, v in ck['net'].items()})

    def mean(self, obs) -> np.ndarray:
        w = self.w
        h = np.tanh(w['body.0.weight'] @ np.asarray(obs, np.float64) + w['body.0.bias'])
        h = np.tanh(w['body.2.weight'] @ h + w['body.2.bias'])
        return w['body.4.weight'] @ h + w['body.4.bias']

    def std(self) -> np.ndarray:
        return np.exp(self.w['log_std'])


def ppo_update(net, opt, obs, u, adv, epochs=10, clip=0.2, target_kl=0.03):
    """Clipped policy-gradient steps on one batch (obs (N, OBS_DIM), u (N, ACT_DIM), adv (N,)).

    Stops early once the policy moved more than target_kl (approximate KL) from the one
    that drew the samples. Returns (last loss, KL, passes done).
    """
    import torch
    dev = next(net.parameters()).device
    obs, u, adv = (torch.as_tensor(np.asarray(x), dtype=torch.float32, device=dev) for x in (obs, u, adv))
    with torch.no_grad():
        old = net.log_prob(obs, u)
    loss_v, kl, done = 0.0, 0.0, 0
    for _ in range(epochs):
        ratio = (net.log_prob(obs, u) - old).exp()
        loss = -torch.min(ratio * adv, ratio.clamp(1 - clip, 1 + clip) * adv).mean()
        opt.zero_grad()
        loss.backward()
        opt.step()
        done += 1
        loss_v = loss.item()
        with torch.no_grad():
            kl = float((old - net.log_prob(obs, u)).mean())
        if kl > target_kl:
            break
    return loss_v, kl, done


def group_advantages(rewards) -> np.ndarray:
    """(G, K) rewards of K endings per placement -> advantages against the placement's own mean."""
    r = np.asarray(rewards, float)
    return (r - r.mean(axis=1, keepdims=True)) / (r.std(axis=1, keepdims=True) + 0.3)


# ---------------------------------------------------------------- image estimate of the observation

def make_vision_net(pretrained=True):
    import torchvision
    from torch import nn
    weights = torchvision.models.ResNet18_Weights.IMAGENET1K_V1 if pretrained else None
    net = torchvision.models.resnet18(weights=weights)
    net.fc = nn.Linear(512, OBS_DIM)
    return net


def _vision_input(images_by_cam, cams):
    """(N, 3, H, W * cameras) float tensor, ImageNet-normalised, the cameras side by side."""
    import torch
    x = np.concatenate([images_by_cam[c] for c in cams], axis=-2)       # (N, H, W*C, 3)
    t = torch.from_numpy(np.ascontiguousarray(x)).permute(0, 3, 1, 2).float().div(255.0)
    mean = torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1)
    std = torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1)
    return (t - mean) / std


class VisionEstimator:
    """Observation (OBS_DIM) from the top-view images at the trigger frame."""

    def __init__(self, path, device=None):
        import torch
        ck = torch.load(path, map_location='cpu', weights_only=False)
        self.cams = ck['cams']
        self.dev = device or ('cuda' if torch.cuda.is_available() else 'cpu')
        self.net = make_vision_net(pretrained=False)
        self.net.load_state_dict(ck['net'])
        self.net.to(self.dev).eval()
        self.torch = torch

    def __call__(self, images: dict) -> np.ndarray:
        x = _vision_input({c: images[c][None] for c in self.cams}, self.cams).to(self.dev)
        with self.torch.no_grad():
            return self.net(x)[0].cpu().numpy().astype(np.float32)


# ---------------------------------------------------------------- one placement, several endings

class Ctx:
    """Per-process simulation, cameras, ACT and gate settings (built once per worker)."""

    def __init__(self, policy_path, cameras_file=None, device=None):
        from .env import Cameras, TowelSim
        from .evaluate import PolicyRunner, gate_config
        from .kin import arms_from_guard
        from .scene import SceneConfig
        cfg = SceneConfig(cameras_file=cameras_file) if cameras_file else SceneConfig()
        self.sim = TowelSim(cfg)
        self.cams = Cameras(self.sim)
        self.runner = PolicyRunner(policy_path, device)
        self.runner.check_cameras(cfg.cameras)
        _, self.limits, self.max_step = gate_config()
        self.kin = arms_from_guard(cfg.guard_file)


def run_placement(ctx, seed, endings, stop_after_judged=0.3, vision_dir=None):
    """ACT up to the trigger on placement `seed`, then one ending per offset of `endings`.

    endings: list of 4-offset arrays (mm), or endings(obs) -> such a list, called at the trigger.
    Returns (obs, [result per ending]); (None, [ACT-alone result]) when the trigger never came.
    """
    from .demo import TASK, placement_for
    from .evaluate import Gate
    from .rollout import Trial
    sim, runner = ctx.sim, ctx.runner
    sim.reset(placement_for(seed, 10.0, 4.0))
    runner.reset()
    gate = Gate(ctx.limits, ctx.max_step, sim.follower_q())
    res = Residual(ctx.kin)
    recent = []

    def on_frame(s, images):
        if vision_dir is not None and res.t_on is None:
            recent.append((images, truth_obs(s)))
            del recent[:-VISION_FRAMES]
        gate.offer(res(s, images, runner(s.follower_q(), images, TASK)))

    trial = Trial(sim, cams=ctx.cams, on_frame=on_frame, through_leader=False)
    ticks = int(round(TRIAL_S * 100))
    n = 0
    while n < ticks and res.t_on is None:
        trial.tick(lambda t, s: gate.tick())
        n += 1
    if res.t_on is None:
        while n < ticks:
            trial.tick(lambda t, s: gate.tick())
            n += 1
        return None, [trial.result()]
    if vision_dir is not None and recent:
        os.makedirs(vision_dir, exist_ok=True)
        np.savez_compressed(os.path.join(vision_dir, f'seed_{seed}.npz'), obs=np.array([o for _, o in recent]),
                            **{f'img_{c}': np.array([im[c] for im, _ in recent]) for c in recent[0][0]})
    if callable(endings):
        endings = endings(res.obs)
    snap = (sim.snapshot(), trial.state(), copy.deepcopy(gate.__dict__), list(runner.policy._action_queue),
            res.state())
    out = []
    for off in endings:
        s_sim, s_trial, s_gate, s_queue, s_res = snap
        sim.restore(s_sim)
        trial.set_state(s_trial)
        gate.__dict__.update(copy.deepcopy(s_gate))
        runner.policy._action_queue.clear()
        runner.policy._action_queue.extend(s_queue)
        res.set_state(s_res)
        res.offset = np.asarray(off, float)
        k = n
        while k < ticks:
            trial.tick(lambda t, s: gate.tick())
            k += 1
            if trial.judged is not None and sim.now >= trial.judged['judged_at_s'] + stop_after_judged:
                break
        r = trial.result()
        r['ik_fail'] = res.ik_fail
        r['trigger_s'] = round(res.t_on, 2)
        out.append(r)
    return res.obs, out


_CTX = None
KEEP = ('half_fold', 'edge_err_left_mm', 'edge_err_right_mm', 'on_mat', 'stage', 'guard_stops', 'ik_fail',
        'judged_at_s', 'trigger_s')


def _train_worker(job):
    global _CTX
    from .cem import reward
    seed, weights, k, rng_seed, args = job
    if _CTX is None:
        _CTX = Ctx(args['policy'], args.get('cameras'), args.get('device'))
    t = time.time()
    pol = NumpyPolicy(weights)
    rng = np.random.default_rng(rng_seed)
    drawn = {}

    def endings(obs):
        mu = pol.mean(obs)
        drawn['u'] = mu + rng.standard_normal((k, ACT_DIM)) * pol.std()
        return [np.zeros(ACT_DIM), offset_mm(mu)] + [offset_mm(x) for x in drawn['u']]

    obs, results = run_placement(_CTX, seed, endings, vision_dir=args.get('vision_dir'))
    return {'seed': seed, 'obs': None if obs is None else obs.tolist(),
            'u': drawn['u'].tolist() if 'u' in drawn else None,
            'rewards': [reward(r) for r in results], 'rows': [{kk: r.get(kk) for kk in KEEP} for r in results],
            'wall_s': round(time.time() - t, 1)}


def train(a):
    import torch
    os.makedirs(a.out, exist_ok=True)
    dev = a.device or ('cuda' if torch.cuda.is_available() else 'cpu')
    net = make_net().to(dev)
    opt = torch.optim.Adam(net.parameters(), lr=a.lr)
    ck_path = os.path.join(a.out, 'ckpt.pt')
    it0, history = 0, []
    if os.path.isfile(ck_path):
        ck = torch.load(ck_path, map_location=dev, weights_only=False)
        was = ck.get('layout', DEFAULT_LAYOUT_NAME)
        if was != layout_name():
            raise SystemExit(f'{ck_path}는 다른 배치("{was}")의 학습입니다. 지금 "{layout_name()}".')
        net.load_state_dict(ck['net'])
        opt.load_state_dict(ck['opt'])
        it0, history = ck['iter'], ck['history']
        print(f'이어서 합니다: {it0}회 끝난 상태', flush=True)
    args = {'policy': os.path.abspath(a.policy), 'cameras': a.cameras and os.path.abspath(a.cameras),
            'device': a.device, 'vision_dir': None if a.no_vision_data else os.path.join(os.path.abspath(a.out), 'vision')}
    log = open(os.path.join(a.out, 'endings.jsonl'), 'a', encoding='utf-8')
    from .pool import RobustPool
    with RobustPool(a.workers, timeout_s=a.iter_timeout) as pool:
        for it in range(it0, a.iters):
            t = time.time()
            pol = NumpyPolicy.from_net(net)
            seeds = [TRAIN_SEED + it * a.seeds + j for j in range(a.seeds)]
            jobs = [(s, pol.w, a.k, [a.rng, it, s], args) for s in seeds]
            outs = pool.map(_train_worker, jobs)
            for o in outs:
                log.write(json.dumps({'iter': it, **{k: v for k, v in o.items() if k != 'obs'}}) + '\n')
            log.flush()
            got = [o for o in outs if o['obs'] is not None]
            if got:
                obs = np.array([o['obs'] for o in got])
                u = np.array([o['u'] for o in got])                       # (G, K, 4)
                rew = np.array([o['rewards'] for o in got])               # (G, 2 + K)
                adv = group_advantages(rew[:, 2:])
                loss, kl, passes = ppo_update(net, opt, np.repeat(obs, a.k, axis=0), u.reshape(-1, ACT_DIM),
                                      adv.reshape(-1), epochs=a.epochs)
                passed = lambda j: int(sum(o['rows'][j]['half_fold'] == 'pass' for o in got))  # noqa: E731
                h = {'iter': it, 'placements': len(outs), 'triggered': len(got),
                     'reward_act': round(float(rew[:, 0].mean()), 3), 'reward_mean_offset': round(float(rew[:, 1].mean()), 3),
                     'reward_sampled': round(float(rew[:, 2:].mean()), 3),
                     'pass_act': passed(0), 'pass_mean_offset': passed(1),
                     'pass_sampled': int(sum(r['half_fold'] == 'pass' for o in got for r in o['rows'][2:])),
                     'sampled': int(len(got) * a.k), 'loss': round(loss, 4), 'kl': round(kl, 5), 'passes': passes,
                     'std_mm': [round(float(x), 1) for x in OFFSET_MAX_MM * np.exp(net.log_std.detach().cpu().numpy())],
                     'mean_offset_mm': np.round(np.mean([offset_mm(NumpyPolicy.from_net(net).mean(x)) for x in obs], 0), 1).tolist(),
                     'wall_s': round(time.time() - t, 1)}
            else:
                h = {'iter': it, 'placements': len(outs), 'triggered': 0, 'wall_s': round(time.time() - t, 1)}
            history.append(h)
            save_atomic({'iter': it + 1, 'net': net.state_dict(), 'opt': opt.state_dict(), 'history': history,
                         'layout': layout_name(),
                         'args': vars(a)}, ck_path)
            save_policy(net, os.path.join(a.out, 'policy.pt'), it + 1)
            print(json.dumps(h, ensure_ascii=False), flush=True)
    return 0


def save_atomic(obj, path):
    """torch.save to a temporary file, then rename: a power cut never leaves a half-written file."""
    import torch
    tmp = path + '.tmp'
    torch.save(obj, tmp)
    os.replace(tmp, path)


def save_policy(net, path, iters):
    save_atomic({'net': {k: v.detach().cpu() for k, v in net.state_dict().items()}, 'iters': iters,
                 'offset_max_mm': OFFSET_MAX_MM, 'trigger_y_m': TRIGGER_Y_M, 'ramp_s': RAMP_S,
                 'obs_names': OBS_NAMES}, path)


def train_vision(a):
    """Fit the image estimator on the frames that `rl2 train` saved; reports held-out error in mm."""
    import torch
    files = sorted(glob.glob(os.path.join(a.data, 'seed_*.npz')))
    if len(files) < 10:
        raise SystemExit(f'{a.data}에 영상 자료가 {len(files)}개뿐입니다. rl2 train을 먼저 돌리세요.')
    rng = np.random.default_rng(0)
    order = rng.permutation(len(files))
    n_val = max(2, int(len(files) * a.val_share))
    split = {'val': [files[i] for i in order[:n_val]], 'train': [files[i] for i in order[n_val:]]}

    def load(fs):
        obs, imgs = [], {}
        for f in fs:
            d = np.load(f)
            obs.append(d['obs'])
            for k in d.files:
                if k.startswith('img_'):
                    imgs.setdefault(k[4:], []).append(d[k])
        return np.concatenate(obs), {k: np.concatenate(v) for k, v in imgs.items()}

    (o_tr, i_tr), (o_va, i_va) = load(split['train']), load(split['val'])
    cams = sorted(i_tr)
    dev = a.device or ('cuda' if torch.cuda.is_available() else 'cpu')
    x_tr, x_va = _vision_input(i_tr, cams), _vision_input(i_va, cams)
    y_tr, y_va = torch.from_numpy(o_tr).float(), torch.from_numpy(o_va).float()
    net = make_vision_net().to(dev)
    opt = torch.optim.AdamW(net.parameters(), lr=a.lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.epochs)
    t0 = time.time()
    for ep in range(a.epochs):
        net.train()
        perm = torch.randperm(len(x_tr))
        for b in range(0, len(perm), a.batch):
            idx = perm[b:b + a.batch]
            xb = x_tr[idx].to(dev)
            xb = xb * (1 + 0.1 * (torch.rand(len(idx), 1, 1, 1, device=dev) - 0.5))   # brightness jitter
            loss = torch.nn.functional.smooth_l1_loss(net(xb), y_tr[idx].to(dev), beta=0.05)
            opt.zero_grad()
            loss.backward()
            opt.step()
        sched.step()
        if ep % 5 == 4 or ep == a.epochs - 1:
            mae = _vision_mae(net, x_va, y_va, dev)
            print(f'[{ep + 1}/{a.epochs}] 검증 평균 절대 오차 {np.round(mae, 1).tolist()} mm', flush=True)
    mae = _vision_mae(net, x_va, y_va, dev)
    torch.save({'net': {k: v.cpu() for k, v in net.state_dict().items()}, 'cams': cams, 'obs_names': OBS_NAMES,
                'val_mae_mm': mae.tolist(), 'n_train': len(x_tr), 'n_val': len(x_va),
                'val_files': [os.path.basename(f) for f in split['val']]}, a.out)
    print(json.dumps({'val_mae_mm': dict(zip(OBS_NAMES, np.round(mae, 1).tolist())), 'n_train': len(x_tr),
                      'n_val': len(x_va), 'wall_s': round(time.time() - t0, 1)}, ensure_ascii=False))
    return 0


def _vision_mae(net, x, y, dev):
    import torch
    net.eval()
    with torch.no_grad():
        p = torch.cat([net(x[b:b + 64].to(dev)).cpu() for b in range(0, len(x), 64)])
    return (p - y).abs().mean(0).numpy() * 100.0


def make_decider(policy_path, obs_mode='truth', vision_path=None, device=None):
    """decide(sim, images) for Residual: the policy's mean offset; keeps the last observation used."""
    pol = NumpyPolicy.load(policy_path)
    vision = VisionEstimator(vision_path, device) if obs_mode == 'image' else None

    def decide(sim, images):
        obs = truth_obs(sim) if vision is None else vision(images)
        decide.last_obs = obs
        return offset_mm(pol.mean(obs))
    decide.last_obs = None
    return decide


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    t = sub.add_parser('train', help='learn the residual policy on top of an ACT checkpoint')
    t.add_argument('--policy', required=True, help='ACT pretrained_model folder')
    t.add_argument('--out', required=True)
    t.add_argument('--iters', type=int, default=20)
    t.add_argument('--seeds', type=int, default=8, help='placements per iteration')
    t.add_argument('--k', type=int, default=6, help='sampled endings per placement')
    t.add_argument('--epochs', type=int, default=10, help='PPO-clip passes over each batch (fewer if the KL passes 0.03)')
    t.add_argument('--lr', type=float, default=1e-3)
    t.add_argument('--workers', type=int, default=8)
    t.add_argument('--device', default=None)
    t.add_argument('--cameras', default=None)
    t.add_argument('--rng', type=int, default=0)
    t.add_argument('--iter-timeout', type=float, default=3600.0,
                   help='seconds an iteration may take before its unfinished placements run again in new workers')
    t.add_argument('--no-vision-data', action='store_true', help='do not save trigger frames for rl2 vision')
    v = sub.add_parser('vision', help='fit the image estimator of the observation')
    v.add_argument('--data', required=True, help='folder of seed_*.npz written by rl2 train')
    v.add_argument('--out', required=True, help='vision.pt')
    v.add_argument('--epochs', type=int, default=40)
    v.add_argument('--batch', type=int, default=32)
    v.add_argument('--lr', type=float, default=3e-4)
    v.add_argument('--val-share', type=float, default=0.15)
    v.add_argument('--device', default=None)
    a = ap.parse_args(argv)
    return train(a) if a.cmd == 'train' else train_vision(a)


if __name__ == '__main__':
    sys.exit(main())
