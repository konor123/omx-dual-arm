"""Scripted half fold: grasp points follow PLAN.md 3.3 and the towel as it lies."""
import numpy as np
import pytest

from omx_sim.expert import HalfFoldExpert
from omx_sim.kin import arms_from_guard
from omx_sim.scene import START_POSE, default_guard_file

FLAT = {'near_left': (-0.15, 0.15), 'far_left': (-0.15, 0.35), 'near_right': (0.15, 0.15), 'far_right': (0.15, 0.35)}


def test_grasp_points_and_start():
    kin = arms_from_guard(default_guard_file())
    ex = HalfFoldExpert(kin, FLAT, np.random.default_rng(0))
    assert np.allclose(ex(0.0), np.tile(START_POSE, 2))
    grasp = ex.segments[1].end
    assert np.allclose(grasp[:, :2], [[-0.12, 0.335], [0.12, 0.335]], atol=1e-9)
    # after grasping, both grippers are closed (0) and the fingertips sit on the grasp points
    t = sum(s.duration for s in ex.segments[:3])
    q = ex(t)
    assert q[5] == 0.0 and q[11] == 0.0
    assert np.allclose(kin['left'].point(q[:6])[:2], grasp[0, :2], atol=1e-6)


def test_follows_a_shifted_towel():
    kin = arms_from_guard(default_guard_file())
    moved = {k: (x + 0.01, y - 0.005) for k, (x, y) in FLAT.items()}
    ex = HalfFoldExpert(kin, moved, np.random.default_rng(0))
    assert np.allclose(ex.segments[1].end[:, :2], [[-0.11, 0.33], [0.13, 0.33]], atol=1e-9)
    assert ex.duration > 10


def test_path_is_feasible_smooth_and_inside_the_gate_ranges():
    from omx_sim.expert import MAX_JUMP
    from omx_sim.scene import RANGE
    kin = arms_from_guard(default_guard_file())
    ex = HalfFoldExpert(kin, FLAT, np.random.default_rng(0))
    q = np.array([ex(t) for t in np.arange(0, ex.duration, 0.01)])
    names = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1')
    for k, name in enumerate(names):
        lo, hi = RANGE[name]
        assert q[:, [k, k + 6]].min() >= lo and q[:, [k, k + 6]].max() <= hi, name
    assert np.abs(np.diff(q[:, [0, 1, 2, 3, 6, 7, 8, 9]], axis=0)).max() <= MAX_JUMP
    # the hand reaches the place point (no hold on an unreachable target)
    t_open = sum(s.duration for s in ex.segments[:7])
    place = ex.segments[5].end
    assert np.allclose(kin['left'].point(ex(t_open)[:6]), place[0], atol=1e-6)
    assert ex(t_open)[5] == pytest.approx(0.8)
    assert 55 <= ex.place_pitch <= 90


def test_unreachable_place_raises():
    kin = arms_from_guard(default_guard_file())
    with pytest.raises(ValueError):
        HalfFoldExpert(kin, FLAT, np.random.default_rng(0), place_shift_mm=(80.0, 80.0))
