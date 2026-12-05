import math
import unittest

import numpy as np

from omx_collision_guard.model import JOINTS, frames
from omx_floor_guard.floor import FloorFilter, lift, lowest, project

LIMIT = 0.003
# Gripper pointing down over the table, about 4 cm out from the base.
DOWN = np.array([0.2, 0.6, 0.35, 0.6, 0.3, 0.4])
# Arm straight out at shoulder height, gripper hanging down into the table.
STRETCHED = np.array([0.0, 1.25, -1.219, 1.5708, 0.0, 0.0])


def height(q):
    return float(lowest(np.asarray(q, float)[None])[0])


def at_height(q, h):
    """q moved straight up or down so that its lowest point is at h."""
    out = np.asarray(q, float)
    for _ in range(10):
        out = lift(out, h - height(out))
    assert abs(height(out) - h) < 1e-7
    return out


def frame(q, index):
    return frames(np.eye(4), np.asarray(q, float)[None])[0, index]


def command(f, q, names=JOINTS, t=0.0):
    index = [JOINTS.index(n) for n in names]
    return f.command(list(names), [([float(q[i]) for i in index], t)])


def pose_of(result, base):
    pose = np.array(base, float)
    for name, value in zip(result.joint_names, result.points[-1][0]):
        pose[JOINTS.index(name)] = value
    return pose


class LowestTest(unittest.TestCase):

    def test_base_joint_does_not_change_height(self):
        for angle in (-1.5, -0.4, 0.0, 0.9, 1.5):
            q = DOWN.copy()
            q[0] = angle
            self.assertAlmostEqual(height(q), height(DOWN), places=9)

    def test_start_pose_is_well_above_the_floor(self):
        self.assertGreater(height(np.zeros(6)), 0.05)

    def test_lift_moves_the_wrist_straight_up(self):
        out = lift(DOWN, 0.02)
        before, after = frame(DOWN, 4), frame(out, 4)
        np.testing.assert_allclose(after[:3, 3] - before[:3, 3], [0, 0, 0.02], atol=1e-9)
        np.testing.assert_allclose(frame(out, 7)[:3, :3], frame(DOWN, 7)[:3, :3], atol=1e-9)
        self.assertAlmostEqual(height(out) - height(DOWN), 0.02, places=9)
        self.assertEqual((out[0], out[4], out[5]), (DOWN[0], DOWN[4], DOWN[5]))
        self.assertAlmostEqual(out[1] + out[2] + out[3], DOWN[1] + DOWN[2] + DOWN[3], places=12)

    def test_lift_out_of_reach(self):
        self.assertLess(height(STRETCHED), 0.0)
        self.assertIsNone(lift(STRETCHED, LIMIT - height(STRETCHED)))


class ProjectTest(unittest.TestCase):

    def test_above_the_limit_is_unchanged(self):
        """TC-STA-021-01: a pose above the limit is not changed."""
        q = at_height(DOWN, 0.010)
        out, how = project(q, LIMIT)
        self.assertIsNone(how)
        np.testing.assert_array_equal(out, q)

    def test_below_the_limit_is_lifted_to_it(self):
        """TC-STA-021-01: lifted to the limit with x, y and gripper orientation kept."""
        for depth in (0.0029, 0.0, -0.01, -0.06):
            q = at_height(DOWN, depth)
            out, how = project(q, LIMIT)
            self.assertEqual(how, 'lift')
            self.assertAlmostEqual(height(out), LIMIT, delta=2e-6)
            np.testing.assert_allclose(frame(out, 7)[:2, 3], frame(q, 7)[:2, 3], atol=1e-9)
            np.testing.assert_allclose(frame(out, 7)[:3, :3], frame(q, 7)[:3, :3], atol=1e-9)

    def test_stretched_arm_still_ends_above_the_limit(self):
        out, how = project(STRETCHED, LIMIT)
        self.assertEqual(how, 'shift')
        self.assertGreaterEqual(height(out), LIMIT - 2e-6)
        self.assertEqual((out[0], out[4], out[5]), (STRETCHED[0], STRETCHED[4], STRETCHED[5]))

    def test_continuous_where_lifting_runs_out(self):
        """TC-STA-021-02: stretching out along the table; no jump where the arm can no longer rise in place."""
        near = at_height(DOWN, -0.01)

        def sweep(s_from, s_to, n):
            last, kinds, step = None, [], 0.0
            for s in np.linspace(s_from, s_to, n + 1):
                out, how = project(near + (STRETCHED - near) * s, LIMIT)
                self.assertGreaterEqual(height(out), LIMIT - 2e-6)
                if last is not None:
                    step = max(step, np.max(np.abs(out - last)))
                kinds.append((s, how))
                last = out
            return kinds, step

        kinds, _ = sweep(0.0, 1.0, 400)
        switch = next(s for s, how in kinds if how == 'shift')
        self.assertEqual(kinds[0][1], 'lift')
        # Near the switch the steps shrink with the command steps (continuous, not a jump).
        _, coarse = sweep(switch - 0.002, switch + 0.002, 40)
        _, fine = sweep(switch - 0.0002, switch + 0.0002, 40)
        self.assertLess(fine, coarse / 2)
        self.assertLess(fine, 0.003)


    def test_every_pose_in_the_working_range_finds_a_pose_above_the_limit(self):
        """TC-STA-021-01: random poses below the limit all end at or above it with joint1, joint5, gripper kept."""
        rng = np.random.default_rng(1)
        low = np.array([-1.57, -1.6, -1.6, -1.8, -3.14, -0.1])
        high = np.array([1.57, 1.7, 1.5, 2.1, 3.14, 1.0])
        poses = rng.uniform(low, high, (3000, 6))
        poses = poses[lowest(poses) < LIMIT]
        self.assertGreater(len(poses), 500)
        for q in poses:
            out, how = project(q, LIMIT)
            self.assertIsNotNone(out, q)
            self.assertGreaterEqual(height(out), LIMIT - 2e-6)
            self.assertEqual((out[0], out[4], out[5]), (q[0], q[4], q[5]))


class FilterTest(unittest.TestCase):

    def setUp(self):
        self.f = FloorFilter(0.0, LIMIT)

    def test_command_above_the_floor_passes_unchanged(self):
        q = at_height(DOWN, 0.02)
        result = command(self.f, q)
        self.assertFalse(result.changed)
        self.assertEqual(result.joint_names, list(JOINTS))
        self.assertEqual(result.points[0][0], [float(v) for v in q])

    def test_pressing_down_stops_at_the_limit(self):
        result = command(self.f, at_height(DOWN, -0.03))
        self.assertTrue(result.changed)
        self.assertAlmostEqual(height(pose_of(result, DOWN)), LIMIT, delta=2e-6)
        self.assertAlmostEqual(result.lifted, 0.033, delta=2e-6)

    def test_sideways_motion_on_the_floor_is_followed(self):
        """TC-STA-021-02: pressing into the table while moving sideways; only the press is taken away."""
        last = None
        for k in range(40):
            q = at_height(DOWN, -0.02 - 0.0005 * k)
            q[0] = -0.4 + 0.02 * k            # base swings sideways
            q[4] = 0.3 - 0.01 * k             # wrist rolls
            q[5] = 0.4 + 0.01 * k             # gripper opens
            result = command(self.f, q)
            out = pose_of(result, q)
            self.assertAlmostEqual(height(out), LIMIT, delta=2e-6)
            self.assertEqual((out[0], out[4], out[5]), (q[0], q[4], q[5]))
            np.testing.assert_allclose(frame(out, 7)[:2, 3], frame(q, 7)[:2, 3], atol=1e-9)
            if last is not None:
                self.assertLess(np.max(np.abs(out - last)), 0.05)
            last = out

    def test_moving_down_through_the_floor_is_continuous(self):
        """TC-STA-021-02: unchanged above the limit, held at it below, no jump."""
        top = at_height(DOWN, 0.02)
        bottom = at_height(DOWN, -0.02)
        last = None
        for s in np.linspace(0, 1, 201):
            q = top + (bottom - top) * s
            out = pose_of(command(self.f, q), q)
            if height(q) >= LIMIT:
                np.testing.assert_array_equal(out, q)
            else:
                self.assertAlmostEqual(height(out), LIMIT, delta=2e-6)
            if last is not None:
                self.assertLess(np.max(np.abs(out - last)), 0.01)
            last = out

    def test_partial_command_needs_a_joint_state(self):
        names = JOINTS[:5]
        q = at_height(DOWN, -0.01)
        self.assertIsNotNone(command(self.f, q, names).dropped)
        self.f.joint_states(list(JOINTS), list(DOWN))
        result = command(self.f, q, names)
        self.assertIsNone(result.dropped)
        self.assertTrue(result.changed)
        self.assertAlmostEqual(height(pose_of(result, DOWN)), LIMIT, delta=2e-6)

    def test_lifted_command_names_the_joints_it_changes(self):
        self.f.joint_states(list(JOINTS), list(DOWN))
        names = ['joint1', 'joint5', 'gripper_joint_1']
        low = at_height(DOWN, -0.01)
        self.f.last = low
        result = command(self.f, low, names)
        self.assertEqual(result.joint_names[:3], names)
        self.assertEqual(sorted(result.joint_names[3:]), ['joint2', 'joint3', 'joint4'])

    def test_measured_height(self):
        q = at_height(DOWN, 0.012)
        self.assertAlmostEqual(self.f.joint_states(list(JOINTS), list(q)), 0.012, places=6)
        self.assertIsNone(FloorFilter(0, LIMIT).joint_states(['joint1'], [0.0]))
        self.assertIsNone(self.f.joint_states(list(JOINTS), [math.nan] * 6))

    def test_floor_height_moves_the_limit(self):
        f = FloorFilter(0.020, LIMIT)
        result = command(f, at_height(DOWN, 0.01))
        self.assertAlmostEqual(height(pose_of(result, DOWN)), 0.023, delta=2e-6)

    def test_dip_between_trajectory_points_is_filled(self):
        """TC-STA-021-03: lifted points fill a dip between two trajectory points."""
        a = at_height(DOWN, 0.0032)
        b = a.copy()
        b[0] += 0.3
        b[1] += 0.25          # reach further out along a path that sags into the table
        b = at_height(b, 0.0032)
        mid = (a + b) / 2
        self.assertLess(height(mid), LIMIT)
        result = self.f.command(list(JOINTS), [(list(a), 0.5), (list(b), 1.5)])
        self.assertTrue(result.changed)
        self.assertGreater(len(result.points), 2)
        times = [t for _, t, _ in result.points]
        self.assertEqual(times, sorted(times))
        poses = [pose_of(type(result)(result.joint_names, [p]), a) for p in result.points]
        for p, q in zip(poses, poses[1:]):
            line = p + (q - p) * np.linspace(0, 1, 11)[:, None]
            self.assertGreater(lowest(line).min(), LIMIT - 0.0005)

    def test_bad_commands_are_dropped(self):
        self.assertIsNotNone(self.f.command(list(JOINTS), []).dropped)
        self.assertIsNotNone(self.f.command(['joint9'], [([0.0], 0.0)]).dropped)
        self.assertIsNotNone(self.f.command(list(JOINTS), [([math.nan] * 6, 0.0)]).dropped)

    def test_speed(self):
        import time
        q = at_height(DOWN, -0.02)
        start = time.perf_counter()
        for _ in range(200):
            command(self.f, q)
        self.assertLess((time.perf_counter() - start) / 200, 0.003)


if __name__ == '__main__':
    unittest.main()
