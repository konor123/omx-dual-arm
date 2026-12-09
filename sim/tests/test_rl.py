"""RL1 (search of the scripted demo's numbers), RL2 (place-correction residual) and their tools."""
import csv

import numpy as np
import pytest

from omx_sim import cem, compare, residual
from omx_sim.expert import DEFAULT_PARAMS, PARAM_SPACE, HalfFoldExpert, expert_kwargs, load_params
from omx_sim.kin import arms_from_guard
from omx_sim.scene import default_guard_file

FLAT = {'near_left': (-0.15, 0.15), 'far_left': (-0.15, 0.35), 'near_right': (0.15, 0.15), 'far_right': (0.15, 0.35)}


@pytest.fixture(scope='module')
def kin():
    return arms_from_guard(default_guard_file())


# ---------------------------------------------------------------- simulation snapshot

def test_trial_snapshot_restore_continues_exactly():
    from omx_sim.env import TowelPlacement, TowelSim
    from omx_sim.rollout import Trial
    from omx_sim.scene import START_POSE, SceneConfig
    sim = TowelSim(SceneConfig(mesh_dir=None))
    sim.reset(TowelPlacement(3, -2, 1))
    q = np.tile(START_POSE, 2)
    q[[1, 7]] += 0.3
    trial = Trial(sim, through_leader=False)
    for _ in range(30):
        trial.tick(lambda t, s: q)
    snap, st = sim.snapshot(), trial.state()
    for _ in range(40):
        trial.tick(lambda t, s: q)
    a_v, a_q, a_lift = sim.towel_vertices(), sim.follower_q(), trial.lift.copy()
    sim.restore(snap)
    trial.set_state(st)
    for _ in range(40):
        trial.tick(lambda t, s: q)
    assert np.array_equal(a_v, sim.towel_vertices())
    assert np.array_equal(a_q, sim.follower_q())
    assert np.array_equal(a_lift, trial.lift)
    sim.restore(snap)          # a snapshot can be used again
    assert sim.now == pytest.approx(snap['data'].time - snap['time0'])


# ---------------------------------------------------------------- RL1

def test_default_params_give_the_hand_tuned_path(kin):
    a = HalfFoldExpert(kin, FLAT, np.random.default_rng(0))
    b = HalfFoldExpert(kin, FLAT, np.random.default_rng(0), **expert_kwargs(None))
    c = HalfFoldExpert(kin, FLAT, np.random.default_rng(0), **expert_kwargs(dict(DEFAULT_PARAMS)))
    assert np.array_equal(a.path, b.path) and np.array_equal(a.path, c.path)
    assert all(lo <= d <= hi for d, lo, hi in PARAM_SPACE.values())


def test_place_pitch_add_tilts_steeper(kin):
    a = HalfFoldExpert(kin, FLAT, np.random.default_rng(0))
    b = HalfFoldExpert(kin, FLAT, np.random.default_rng(0), place_pitch_add=10.0)
    assert b.place_pitch >= a.place_pitch + 10.0 or b.place_pitch == a.place_pitch
    assert b.place_pitch > a.place_pitch


def test_expert_params_checked_and_loaded(tmp_path):
    with pytest.raises(ValueError):
        expert_kwargs({'place_shift': 3.0})
    p = tmp_path / 'best.json'
    p.write_text('{"params": {"place_z_mm": 30.0}}')
    assert load_params(str(p)) == {'place_z_mm': 30.0}
    assert expert_kwargs(load_params(str(p)))['place_z_mm'] == 30.0
    assert load_params(None) is None


def test_reward_orders_outcomes():
    ok = {'edge_err_left_mm': 5.0, 'edge_err_right_mm': 8.0, 'half_fold': 'pass', 'on_mat': True, 'stage': 'pass'}
    near = dict(ok, edge_err_right_mm=20.0, half_fold='fail', stage='place')
    off = dict(near, on_mat=False, stage='off_mat')
    assert cem.reward(ok) > cem.reward(near) > cem.reward(off)
    assert cem.reward({'stage': 'expert_infeasible'}) == -12.0
    assert cem.reward(dict(near, edge_err_left_mm=500.0)) == pytest.approx(-10.0)


def test_cem_finds_the_peak_of_a_toy_reward():
    lo, hi = cem.bounds()
    target = lo + (hi - lo) * 0.3
    mean, std = cem.to_vec(DEFAULT_PARAMS), (hi - lo) * 0.2
    rng = np.random.default_rng(0)
    for _ in range(30):
        x = np.vstack([mean[None], cem.sample(rng, mean, std, 15)])
        score = -(((x - target) / (hi - lo)) ** 2).sum(axis=1)
        mean, std = cem.cem_step(mean, std, x, score, 4, 0.7, (hi - lo) * 0.01)
    assert np.all(np.abs(mean - target) <= (hi - lo) * 0.05)
    assert np.all((cem.sample(rng, mean, std * 100, 50) >= lo) & (cem.sample(rng, mean, std * 100, 50) <= hi))
    assert cem.to_params(cem.to_vec(DEFAULT_PARAMS)) == DEFAULT_PARAMS


# ---------------------------------------------------------------- RL2

def _place_pose(kin):
    ex = HalfFoldExpert(kin, FLAT, np.random.default_rng(0))
    t_open = sum(s.duration for s in ex.segments[:6])
    return ex(t_open)


def test_apply_offset_moves_the_fingertips_in_the_table_plane(kin):
    q = _place_pose(kin)
    same, fails = residual.apply_offset(kin, q, np.zeros(4))
    assert fails == 0 and np.array_equal(same, q)
    off = np.array([6.0, 4.0, -5.0, 8.0])
    moved, fails = residual.apply_offset(kin, q, off)
    assert fails == 0
    for k, arm in enumerate(('left', 'right')):
        d = kin[arm].point(moved[6 * k:6 * k + 6]) - kin[arm].point(q[6 * k:6 * k + 6])
        assert np.allclose(d * 1000, [off[2 * k], off[2 * k + 1], 0.0], atol=1e-6)
        assert moved[6 * k + 5] == q[6 * k + 5]          # gripper untouched
    far, fails = residual.apply_offset(kin, q, np.array([0.0, 0.0, 0.0, -400.0]))
    assert fails == 1 and np.array_equal(far[6:], q[6:])   # unreachable: ACT's target kept


class FakeSim:
    """What Residual reads: follower grippers, fingertips, clock, towel corners."""

    def __init__(self):
        self.g, self.y, self.now = 0.0, 0.33, 0.0
        self.corner_ids = {'near_left': 0, 'far_left': 1, 'near_right': 2, 'far_right': 3}

    def follower_q(self):
        q = np.zeros(12)
        q[[5, 11]] = self.g
        return q

    def tcp(self, arm):
        return np.array([-0.12 if arm == 'left' else 0.12, self.y, 0.05])

    def towel_vertices(self):
        return np.array([[-0.15, 0.15, 0.007], [-0.15, 0.2, 0.04], [0.15, 0.15, 0.007], [0.15, 0.2, 0.04]])


def test_residual_decides_once_after_grasp_near_the_operator(kin):
    calls = []

    def decide(sim, images):
        calls.append(sim.now)
        return [5.0, 0.0, -5.0, 99.0]       # clipped to the limit

    res = residual.Residual(kin, decide)
    sim = FakeSim()
    q = _place_pose(kin)
    sim.y = 0.20
    assert np.array_equal(res(sim, None, q), q)          # not grasped yet: no trigger even when near
    sim.g = 0.8
    res(sim, None, q)
    sim.g, sim.y = 0.0, 0.30
    res(sim, None, q)                                    # grasped, still far
    assert res.t_on is None
    sim.y, sim.now = 0.20, 7.0
    assert np.array_equal(res(sim, None, q), q)          # trigger frame: unchanged (weight 0)
    assert calls == [7.0] and res.offset[3] == residual.OFFSET_MAX_MM
    assert res.obs.shape == (residual.OBS_DIM,) and res.obs[1] == pytest.approx(0.5)   # far-near y in 100 mm
    sim.now = 7.0 + residual.RAMP_S / 2
    half = res(sim, None, q)
    d = kin['left'].point(half[:6]) - kin['left'].point(q[:6])
    assert d[0] * 1000 == pytest.approx(2.5, abs=1e-6)
    sim.now = 9.0
    res(sim, None, q)
    assert calls == [7.0]


def test_policy_update_and_numpy_forward():
    import torch
    torch.manual_seed(0)
    net = residual.make_net()
    obs = np.random.default_rng(0).normal(size=(5, residual.OBS_DIM)).astype(np.float32)
    pol = residual.NumpyPolicy.from_net(net)
    assert np.allclose(pol.mean(obs[0]), 0.0)                # starts at the zero offset
    assert np.allclose(residual.offset_mm(pol.mean(obs[0])), 0.0)
    # reward is higher for larger u[0]: the mean should move that way
    u = np.random.default_rng(1).normal(size=(5, 6, residual.ACT_DIM)) * 0.5
    adv = residual.group_advantages(u[:, :, 0])
    assert np.allclose(adv.mean(axis=1), 0.0, atol=1e-9)
    opt = torch.optim.Adam(net.parameters(), lr=1e-2)
    for _ in range(5):
        residual.ppo_update(net, opt, np.repeat(obs, 6, axis=0), u.reshape(-1, 4), adv.reshape(-1))
    pol = residual.NumpyPolicy.from_net(net)
    assert np.mean([pol.mean(o)[0] for o in obs]) > 0.05
    with torch.no_grad():
        ref = net(torch.from_numpy(obs)).numpy()
    assert np.allclose(np.array([pol.mean(o) for o in obs]), ref, atol=1e-5)


# ---------------------------------------------------------------- compare and evaluate options

def _write_eval(folder, outcomes):
    folder.mkdir()
    with open(folder / 'trials.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['trial', 'seed', 'half_fold', 'edge_err_left_mm', 'edge_err_right_mm', 'stage'])
        w.writeheader()
        for i, (ok, err) in enumerate(outcomes):
            w.writerow({'trial': i + 1, 'seed': 50000 + i, 'half_fold': 'pass' if ok else 'fail',
                        'edge_err_left_mm': 3.0, 'edge_err_right_mm': err, 'stage': 'pass' if ok else 'place'})


def test_compare_table_and_paired_counts(tmp_path):
    _write_eval(tmp_path / 'a', [(True, 5), (False, 40), (False, 30), (True, 9)])
    _write_eval(tmp_path / 'b', [(True, 6), (True, 10), (True, 12), (False, 20)])
    named = [('a', compare.load(str(tmp_path / 'a'))), ('b', compare.load(str(tmp_path / 'b'), 50000, 50002))]
    text = compare.table(named)
    assert '**2 / 4**' in text and '**3 / 3**' in text
    assert '2 / 0, p = 0.50 (3곳)' in text
    assert compare.sign_test_p(0, 0) == 1.0
    assert compare.sign_test_p(0, 6) == pytest.approx(2 / 64)


def test_eval_refuses_inconsistent_residual_options(tmp_path):
    from omx_sim.evaluate import main
    with pytest.raises(SystemExit):
        main(['--expert', '--residual', 'x.pt', '--out', str(tmp_path)])
    with pytest.raises(SystemExit):
        main(['--policy', 'p', '--residual', 'x.pt', '--residual-obs', 'image', '--out', str(tmp_path)])
