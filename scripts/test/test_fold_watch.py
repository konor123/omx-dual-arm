"""scripts/fold_watch.py 와 scripts/return_start.py 의 순수 로직 단위 시험."""

import math
import os
import sys
import unittest

import numpy as np

SCRIPTS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(SCRIPTS)
for p in (SCRIPTS, os.path.join(REPO, 'learning'), os.path.join(REPO, 'examples'), os.path.join(REPO, 'omx_collision_guard')):
    if p not in sys.path:
        sys.path.insert(0, p)

import fold_watch as fw  # noqa: E402
import make_towel300_dataset as gen  # noqa: E402
import real_towel as rt  # noqa: E402
import return_start as rs  # noqa: E402


def _geom(cx=-90.0, cy=160.0, width=165.0, depth=160.0, fill=0.90):
    return {
        'center': (cx, cy),
        'width': width,
        'depth': depth,
        'area': width * depth * fill,
        'left': cx - width / 2,
        'right': cx + width / 2,
        'near': cy - depth / 2,
        'far': cy + depth / 2,
    }


def _arm_q_for_tip(arm: str, x: float, y: float, z: float, pitch: float = 65.0):
    return gen.solve(arm, x, y, z, pitch, None) + [0.4]


class FoldWatchTest(unittest.TestCase):

    def test_tip_fk_matches_real_towel_fk(self):
        cases = [
            ('left', [0.1, -1.2, 1.3, 1.1, 0.0, 0.5]),
            ('right', [-0.2, -0.9, 1.0, 0.9, 0.1, -0.1]),
            ('left', [-0.3, -1.7, 1.5, 1.5, -0.2, 0.0]),
        ]
        for arm, q in cases:
            np.testing.assert_allclose(fw.tip_fk(arm, q), rt.fk(arm, q), atol=1e-6)

    def test_completion_watcher_guards_against_occlusion_and_early_triggers(self):
        before = _geom(cx=0.0, cy=240.0, width=320.0, depth=300.0, fill=0.95)
        folded = _geom(cx=-90.0, cy=165.0, width=165.0, depth=160.0, fill=0.91)
        unfolded = _geom(cx=0.0, cy=240.0, width=310.0, depth=260.0, fill=0.92)
        poor_fill = _geom(cx=-90.0, cy=165.0, width=165.0, depth=160.0, fill=0.65)

        q_park_l = [math.radians(v) for v in (5.1, -100.0, 93.0, 91.9, -1.9, 39.3)]
        q_park_r = [math.radians(v) for v in (-3.4, -100.0, 87.4, 89.9, -0.6, 39.3)]
        q_high_r = _arm_q_for_tip('right', -80.0, 165.0, 120.0)
        q_over_r = _arm_q_for_tip('right', -80.0, 165.0, 40.0)

        w = fw.CompletionWatcher(folds=2, min_elapsed_s=8.0, hold_s=1.2)
        w.set_initial(before, total_px=160000, started_at=0.0)

        # 1. 최소 경과 시간 전에는 완료되지 않는다
        st = w.update(5.0, folded, total_px=45000, dominance=0.95, left_q=q_park_l, right_q=q_park_r)
        self.assertFalse(st['completed'])
        self.assertIn('대기', st['reason'])

        # 2. 팔이 수건 위를 낮은 높이로 가리고 있으면 완료되지 않는다
        st = w.update(10.0, folded, total_px=45000, dominance=0.95, left_q=q_park_l, right_q=q_over_r)
        self.assertFalse(st['completed'])
        self.assertFalse(st['arms_clear'])

        # 3. 마스크가 여러 덩어리로 나뉘거나(dominance < 0.85) 전체 면적이 크면 거절한다
        st = w.update(10.2, folded, total_px=45000, dominance=0.70, left_q=q_park_l, right_q=q_park_r)
        self.assertFalse(st['completed'])
        st = w.update(10.4, folded, total_px=90000, dominance=0.95, left_q=q_park_l, right_q=q_park_r)
        self.assertFalse(st['completed'])

        # 4. 접기 기준 미달이나 채움 부족은 거절한다
        self.assertFalse(w.update(10.6, unfolded, total_px=45000, dominance=0.95, left_q=q_park_l, right_q=q_park_r)['completed'])
        self.assertFalse(w.update(10.8, poor_fill, total_px=45000, dominance=0.95, left_q=q_park_l, right_q=q_park_r)['completed'])

        # 5. 중심이 크게 흔들리면 연속 시간이 다시 쌓인다
        self.assertFalse(w.update(11.0, folded, total_px=45000, dominance=0.95, left_q=q_park_l, right_q=q_park_r)['completed'])
        shifted = _geom(cx=-65.0, cy=165.0, width=165.0, depth=160.0, fill=0.91)
        st = w.update(12.3, shifted, total_px=45000, dominance=0.95, left_q=q_park_l, right_q=q_high_r)
        self.assertFalse(st['completed'])
        self.assertAlmostEqual(st['held_s'], 0.0)

        # 6. 안정 상태가 hold_s 이상 이어지면 완료 확정(래치)
        self.assertFalse(w.update(13.0, shifted, total_px=45000, dominance=0.95, left_q=q_park_l, right_q=q_high_r)['completed'])
        done = w.update(13.6, shifted, total_px=45000, dominance=0.95, left_q=q_park_l, right_q=q_high_r)
        self.assertTrue(done['completed'])
        self.assertTrue(w.completed)
        # 완료 뒤에는 상태가 고정된다
        self.assertTrue(w.update(14.0, unfolded, total_px=150000, dominance=0.5, left_q=q_park_l, right_q=q_over_r)['completed'])


class ReturnStartTest(unittest.TestCase):

    def test_quintic_plan_endpoints_and_speed_limit(self):
        q0 = np.zeros(12)
        q1 = np.array([0.5, -1.2, 1.0, 0.8, -0.3, 0.6] + [-0.4, -1.1, 0.9, 0.7, 0.2, 0.5])
        speed = 0.3
        fps = 15
        pl = rs.quintic_plan(q0, q1, speed=speed, fps=fps)
        np.testing.assert_allclose(pl[0], q0)
        np.testing.assert_allclose(pl[-1], q1)
        vel = np.abs(np.diff(pl, axis=0)) * fps
        self.assertLessEqual(float(vel.max()), speed + 1e-6)
        self.assertLess(float(vel[0].max()), 0.02)
        self.assertLess(float(vel[-1].max()), 0.02)

    def test_plan_return_orders_safest_arm_first_and_skips_already_at_target(self):
        start_l = [math.radians(v) for v in (5.1, -100.0, 93.0, 91.9, -1.9, 39.3)]
        start_r = [math.radians(v) for v in (-3.4, -100.0, 87.4, 89.9, -0.6, 39.3)]
        target = np.array(start_l + start_r)

        # 이미 목표 안에 있으면 빈 계획을 돌린다
        order0, gap0, phases0 = rs.plan_return(target, target, 0.3)
        self.assertEqual(order0, [])
        self.assertEqual(phases0, [])
        self.assertTrue(math.isinf(gap0))

        # 왼팔이 안쪽에 머무르고 오른팔이 바깥쪽 -> 오른팔이 먼저 start로 가거나 더 넓은 순서 선택
        cur_l = gen.solve('left', -20.0, 220.0, 40.0, 70.0, None) + [0.4]
        cur_r = gen.solve('right', 140.0, 140.0, 80.0, 70.0, None) + [0.4]
        cur = np.array(cur_l + cur_r)
        order, gap_mm, phases = rs.plan_return(cur, target, 0.3)
        self.assertEqual(len(order), 2)
        self.assertGreaterEqual(gap_mm, 25.0)
        self.assertEqual([p[0] for p in phases], order)

        # 두 팔이 이미 너무 붙어 있으면(25 mm 미만) 거부한다
        near_l = gen.solve('left', -5.0, 220.0, 40.0, 70.0, None) + [0.0]
        near_r = gen.solve('right', 5.0, 220.0, 40.0, 70.0, None) + [0.0]
        with self.assertRaises(ValueError):
            rs.plan_return(np.array(near_l + near_r), target, 0.3, min_gap_mm=25.0)

    def test_gate_ready_for_return(self):
        self.assertEqual(rs.gate_ready_for_return('{"active": false, "stopping": false, "blocked": null}'), (True, None))
        self.assertFalse(rs.gate_ready_for_return('{"active": true, "stopping": false, "blocked": null}')[0])
        self.assertFalse(rs.gate_ready_for_return('{"active": false, "stopping": true, "blocked": null}')[0])
        self.assertFalse(rs.gate_ready_for_return('{"active": false, "stopping": false, "blocked": "unconfirmed"}')[0])
        self.assertFalse(rs.gate_ready_for_return(None)[0])
        self.assertFalse(rs.gate_ready_for_return('{bad')[0])

    def test_arrival_errors_allows_gripper_sag_but_catches_arm_miss(self):
        target = [math.radians(v) for v in (5.1, -100.0, 93.0, 91.9, -1.9, 39.3)]
        arm_tol = math.radians(3.5)
        grip_tol = math.radians(15.0)

        sagged = list(target)
        sagged[1] += math.radians(2.5)
        sagged[5] -= math.radians(9.0)
        self.assertEqual(rs.arrival_errors(sagged, target, arm_tol, grip_tol), [])

        arm_miss = list(target)
        arm_miss[2] += math.radians(5.0)
        self.assertEqual([j for j, _ in rs.arrival_errors(arm_miss, target, arm_tol, grip_tol)], ['joint3'])

        grip_miss = list(target)
        grip_miss[5] -= math.radians(20.0)
        self.assertEqual([j for j, _ in rs.arrival_errors(grip_miss, target, arm_tol, grip_tol)], ['gripper_joint_1'])


if __name__ == '__main__':
    unittest.main()
