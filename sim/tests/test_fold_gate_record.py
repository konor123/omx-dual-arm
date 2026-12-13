"""Half-fold judgement, policy gate wrapper, dataset features and the train command."""
import numpy as np
import pytest

from omx_sim import fold_check
from omx_sim.evaluate import Gate, gate_config, wilson
from omx_sim.record import features
from omx_sim.scene import SceneConfig
from omx_sim.train import command
from dual_arm import DUAL_JOINTS

NX, NY = 25, 17   # 300 x 200 mm at 12.5 mm


def flat(nx=NX, ny=NY, w=0.3, d=0.2, y0=0.15):
    xs = np.linspace(-w / 2, w / 2, nx)
    ys = np.linspace(y0, y0 + d, ny)
    return np.array([[x, y, 0.007] for x in xs for y in ys])


def corners(nx=NX, ny=NY):
    return {'near_left': 0, 'far_left': ny - 1, 'near_right': (nx - 1) * ny, 'far_right': nx * ny - 1}


def half_folded(shift_mm=0.0):
    """Ideal half fold: the far half mirrored onto the near half about y = 0.25, moved by shift_mm in y."""
    v = flat()
    far = v[:, 1] > 0.25 + 1e-9
    v[far, 1] = 0.5 - v[far, 1] + shift_mm / 1000
    v[far, 2] = 0.011
    return v


MAT = ((-250, 250), (80, 450))


def test_flat_towel_fails_with_200mm_corners():
    r = fold_check.half_fold(flat(), corners(), NX, NY, *MAT, 0.06)
    assert r['half_fold'] == 'fail'
    assert r['edge_err_left_mm'] == pytest.approx(200, abs=0.1)
    assert r['area_ratio'] == pytest.approx(1.0, abs=0.05)


def test_ideal_half_fold_passes_and_halves_area():
    r = fold_check.half_fold(half_folded(), corners(), NX, NY, *MAT, 0.06)
    assert r['half_fold'] == 'pass'
    assert r['edge_err_left_mm'] == pytest.approx(0, abs=0.1)
    assert r['area_ratio'] == pytest.approx(0.5, abs=0.05)
    assert r['far_over_near'] > 0.95


def test_tolerance_is_15mm():
    assert fold_check.half_fold(half_folded(14), corners(), NX, NY, *MAT, 0.06)['half_fold'] == 'pass'
    assert fold_check.half_fold(half_folded(16), corners(), NX, NY, *MAT, 0.06)['half_fold'] == 'fail'


def test_off_mat_fails():
    v = half_folded()
    v[0, 0] = -0.3
    assert fold_check.half_fold(v, corners(), NX, NY, *MAT, 0.06)['on_mat'] is False


def test_released_needs_open_and_50mm():
    v = flat()
    far_tcp = np.array([0.0, 0.25, 0.08])
    near_tcp = np.array([0.0, 0.25, 0.03])
    assert fold_check.released([far_tcp, far_tcp], [0.8, 0.8], v)
    assert not fold_check.released([far_tcp, near_tcp], [0.8, 0.8], v)
    assert not fold_check.released([far_tcp, far_tcp], [0.8, 0.1], v)


def test_gate_refuses_out_of_range_and_clamps_steps():
    _, limits, max_step = gate_config()
    start = np.zeros(12)
    gate = Gate(limits, max_step, start)
    bad = np.zeros(12)
    bad[0] = 3.0                     # joint1 beyond +-90 deg
    assert not gate.offer(bad)
    assert gate.refused == 1
    good = np.zeros(12)
    good[1] = 0.5
    assert gate.offer(good)
    q = gate.tick()
    assert q[1] == pytest.approx(max_step['left'][1])
    for _ in range(100):
        q = gate.tick()
    assert q[1] == pytest.approx(0.5)


def test_dataset_features_match_omx_dual():
    import os
    old = os.path.join(os.path.dirname(__file__), '..', 'cameras_top_side.yaml')
    f = features(SceneConfig(cameras_file=old, mesh_dir=None).cameras)
    assert f['observation.state']['names'] == list(DUAL_JOINTS)
    assert f['action']['names'] == list(DUAL_JOINTS)
    assert list(k for k in f if k.startswith('observation.images.')) == [
        'observation.images.top', 'observation.images.side']      # scripts/dual_arm.py CAMERAS
    assert f['observation.images.top']['shape'] == (240, 320, 3)
    # the default file: two top views (real omx_dual recording does not take these names yet)
    f = features(SceneConfig(mesh_dir=None).cameras)
    assert f['observation.state']['names'] == list(DUAL_JOINTS)
    assert list(k for k in f if k.startswith('observation.images.')) == [
        'observation.images.top_left', 'observation.images.top_right']
    assert f['observation.images.top_right']['shape'] == (240, 320, 3)


def test_train_command_uses_act_chunk_50():
    cmd = command('ds', 'out', 100, 8, 50, 'cpu', 0)
    assert '--policy.type=act' in cmd and '--policy.chunk_size=50' in cmd and '--batch_size=8' in cmd


def test_wilson_interval():
    assert wilson(21, 30) == pytest.approx((0.521, 0.833), abs=0.002)


def test_failure_stage():
    from omx_sim.rollout import stage
    base = {'half_fold': 'fail', 'far_lift_mm': [40, 40], 'far_travel_mm': [190, 190], 'on_mat': True,
            'end_worse_corner_mm': 30}
    assert stage(dict(base, far_lift_mm=[40, 5])) == 'grasp'
    assert stage(dict(base, far_travel_mm=[190, 60])) == 'carry'
    assert stage(dict(base, fail_reason='not_released')) == 'release'
    assert stage(dict(base, on_mat=False)) == 'off_mat'
    assert stage(base) == 'place'
    assert stage(dict(base, half_fold='pass', end_worse_corner_mm=8)) == 'pass'
    assert stage(dict(base, half_fold='pass')) == 'pass_dragged'
    assert stage(dict(base, half_fold='pass', fail_reason='guard_stop')) == 'guard_stop'
