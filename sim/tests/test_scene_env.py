"""Scene, kinematics, leader input and the guarded command path of the simulation."""
import numpy as np
import pytest

from omx_sim.env import TowelPlacement, TowelSim
from omx_sim.kin import arms_from_guard
from omx_sim.leader_input import LeaderInput, ramp
from omx_sim.scene import START_POSE, SceneConfig, build_model, default_guard_file
from omx_collision_guard.layout import load
from omx_collision_guard.model import frames
from dual_arm import DUAL_JOINTS


@pytest.fixture(scope='module')
def sim():
    return TowelSim(SceneConfig(cloth_spacing=25.0, cloth_selfcollide='none'))


def test_model_has_four_arms_towel_and_cameras():
    cfg = SceneConfig(cloth_spacing=25.0)
    m = build_model(cfg)
    names = [m.joint(i).name for i in range(m.njnt)]
    for arm in ('left', 'right', 'leader_left', 'leader_right'):
        for j in ('joint1', 'joint5', 'gripper_joint_1'):
            assert f'{arm}/{j}' in names
    assert m.nflex == 1
    assert {m.camera(i).name for i in range(m.ncam)} >= set(cfg.cameras) == {'top_left', 'top_right'}


def test_follower_frames_match_collision_guard_model(sim):
    """Simulated links stand where omx_collision_guard thinks they are."""
    import mujoco
    layout = load(default_guard_file())
    rng = np.random.default_rng(0)
    for _ in range(5):
        q = rng.uniform(-0.8, 0.8, 12)
        sim.data.qpos[sim.ix.follower_qpos] = q
        mujoco.mj_kinematics(sim.model, sim.data)
        for k, arm in enumerate(('left', 'right')):
            f = frames(layout.arms[arm].base_t, q[6 * k:6 * k + 6])[0]
            for link in (1, 3, 5):
                got = sim.data.body(f'{arm}/link{link}').xpos
                assert np.allclose(got, f[link][:3, 3], atol=1e-6)
    sim.reset()


def test_towel_placement_and_corners():
    s = TowelSim(SceneConfig(cloth_spacing=25.0, cloth_selfcollide='none'))
    v = s.towel_vertices()
    c = s.corner_ids
    assert np.allclose(v[c['near_left']][:2], (-0.15, 0.15), atol=0.003)
    assert np.allclose(v[c['far_right']][:2], (0.15, 0.35), atol=0.003)
    s.reset(TowelPlacement(dx=10, dy=-5, yaw_deg=0))
    v = s.towel_vertices()
    assert np.allclose(v[c['near_left']][:2], (-0.14, 0.145), atol=0.003)


def test_ik_roundtrip_both_arms():
    kin = arms_from_guard(default_guard_file())
    for arm, x in (('left', -0.12), ('right', 0.12)):
        q = kin[arm].solve((x, 0.335, 0.005), 55)
        assert q is not None
        assert np.allclose(kin[arm].point(q), (x, 0.335, 0.005), atol=1e-6)
        assert abs(kin[arm].pitch(q) - 55) < 1e-6


def test_leader_keys_move_tip_without_drift_and_mirror():
    kin = arms_from_guard(default_guard_file())
    inp = LeaderInput(kin)
    assert inp.key('1')
    start = kin['left'].point(inp.q[:6]).copy()
    for _ in range(10):
        inp.key('w')
    for _ in range(10):
        inp.key('s')
    assert np.allclose(kin['left'].point(inp.q[:6]), start, atol=1e-9)
    inp.key('tab')
    right0 = kin['right'].point(inp.q[6:]).copy()
    inp.key('d')            # left +X, mirrored right -X
    assert kin['right'].point(inp.q[6:])[0] == pytest.approx(right0[0] - 0.005)
    g = inp.q[5]
    inp.key('e')
    assert inp.q[5] == pytest.approx(g - 0.1)


def test_unreachable_key_keeps_targets():
    kin = arms_from_guard(default_guard_file())
    inp = LeaderInput(kin)
    inp.key('1')
    for _ in range(200):
        inp.key('w')         # walks out of reach; the last reachable pose stays
    assert kin['left'].solve(kin['left'].point(inp.q[:6]), inp.pitch['left']) is not None
    assert '닿지 않는' in inp.message


def test_ramp_limits_step():
    assert np.allclose(ramp([0, 0], [1, -1], 0.1), [0.1, -0.1])


def test_follower_follows_leader_through_guard(sim):
    sim.reset()
    kin = arms_from_guard(default_guard_file())
    inp = LeaderInput(kin)
    inp.key('1')
    lt = np.tile(START_POSE, 2)
    for _ in range(300):
        lt = ramp(lt, inp.q, 0.015)
        sim.set_leader_targets(lt)
        sim.advance(1, lambda s: s.leader_q())
    assert np.abs(sim.follower_q() - inp.q).max() < 0.03
    assert not sim.events


def test_guard_rejects_colliding_command(sim):
    """Both hands sent to the same spot between the arms: the guard does not pass it."""
    sim.reset()
    kin = arms_from_guard(default_guard_file())
    ql = kin['left'].solve((0.0, 0.25, 0.08), 45, gripper=0.5)
    qr = kin['right'].solve((0.0, 0.25, 0.08), 45, gripper=0.5)
    target = np.concatenate([ql, qr])
    for _ in range(200):
        sim.advance(1, lambda s: target)
    assert any(e.kind in ('reject', 'stop') for e in sim.events)
    from omx_collision_guard.distance import clearance
    layout = load(default_guard_file())
    q = sim.follower_q()
    gap = clearance(layout.arms['left'], q[None, :6], layout.arms['right'], q[None, 6:])[0]
    assert gap > layout.stop_clearance * 0.5


def test_dual_joint_names_order():
    assert DUAL_JOINTS[0] == 'left_joint1' and DUAL_JOINTS[-1] == 'right_gripper_joint_1'
    assert len(DUAL_JOINTS) == 12
