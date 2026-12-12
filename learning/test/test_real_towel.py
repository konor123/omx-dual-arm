"""real_towel.py 의 순수 함수: 기구, 계획 속도, 카메라 보정, 수건 검출, 접기 계획."""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import clip_actions  # noqa: E402
import fix_spread as fs  # noqa: E402
import make_towel300_dataset as gen  # noqa: E402
import real_towel as rt  # noqa: E402

try:
    import cv2  # noqa: F401
    HAVE_CV2 = True
except ImportError:
    HAVE_CV2 = False


def camera():
    K = np.array([[600, 0, 320], [0, 600, 240], [0, 0, 1.0]])
    R = np.array([[-1, 0, 0], [0, 1, 0], [0, 0, -1.0]])
    C = np.array([0, 0.2, 0.6])
    P = K @ np.c_[R, -R @ C]
    return P / P[2, 3]


class Kinematics(unittest.TestCase):
    def test_fk_inverts_solve(self):
        for arm, (x, y, z, p) in [('left', (-100, 200, 5, 30)), ('right', (150, 300, 40, 60)),
                                  ('left', (-190, 110, 140, 70))]:
            q = gen.solve(arm, x, y, z, p, None)
            np.testing.assert_allclose(rt.fk(arm, q), (x, y, z), atol=0.01)

    def test_start_pose_is_reachable_and_outside(self):
        q = rt.start_q()
        self.assertEqual(q.shape, (12,))
        np.testing.assert_allclose(rt.fk('left', q[:6]), rt.START['left'], atol=0.01)


class Plans(unittest.TestCase):
    def towel(self, cx=0.0, near=125.0, w=300.0, d=300.0):
        xs = np.linspace(cx - w / 2, cx + w / 2, 200)
        ys = np.linspace(near, near + d, 200)
        out = np.r_[np.c_[xs, np.full_like(xs, near)], np.c_[xs, np.full_like(xs, near + d)],
                    np.c_[np.full_like(ys, cx - w / 2), ys], np.c_[np.full_like(ys, cx + w / 2), ys]]
        return {'outline': out.astype(np.float32), 'left': cx - w / 2, 'right': cx + w / 2,
                'near': near, 'far': near + d, 'width': w, 'depth': d, 'area': w * d,
                'center': (cx, near + d / 2), 'angle': 0.0}

    def check(self, plan):
        step = np.abs(np.diff(plan, axis=0)) * rt.FPS
        self.assertLessEqual(step[:, [0, 1, 2, 3, 4, 6, 7, 8, 9, 10]].max(), 1.0)   # 관문 1 rad/s
        lo = np.array([g[0] for g in gen.GATE])
        hi = np.array([g[1] for g in gen.GATE])
        for arm in (slice(0, 4), slice(6, 10)):
            self.assertTrue((plan[:, arm] >= lo).all() and (plan[:, arm] <= hi).all())

    def test_drag_then_fold(self):
        q0 = rt.start_q()
        tips0 = {a: (*rt.START[a], rt.START_GRIP, rt.START_PITCH) for a in rt.ARMS}
        g = self.towel(cx=10, near=130)
        keys, end = rt.drag_keys(g, rt.gen.MAT)
        plan, names, tips = rt.plan_cart(keys, tips0, {'left': list(q0[0:5]), 'right': list(q0[6:11])})
        self.check(plan)
        self.assertAlmostEqual(tips[-1]['left'][1], rt.DRAG_TO + 20, places=3)
        moved = self.towel(cx=0, near=rt.DRAG_TO - rt.GRASP)
        fold = rt.fold_keys(moved, rt.gen.MAT)
        plan2, names2, tips2 = rt.plan_cart(fold, end, {'left': list(plan[-1][0:5]), 'right': list(plan[-1][6:11])})
        self.check(plan2)
        grasp = [t for t, n in zip(tips2, names2) if n == 'fold1_grasp'][-1]
        self.assertAlmostEqual(grasp['left'][1], moved['far'] - rt.GRASP, delta=1)
        self.assertGreater(rt.arm_gap(plan2), 25)
        strip = self.towel(cx=0, near=rt.DRAG_TO - rt.GRASP, d=150)
        q2 = {'left': list(plan2[-1][0:5]), 'right': list(plan2[-1][6:11])}
        plan3, names3, tips3 = rt.plan_cart(rt.fold2_keys(strip, rt.gen.MAT) + rt.home_keys(), fold[-1][1], q2)
        self.check(plan3)
        self.assertGreater(rt.arm_gap(plan3), 25)
        grasp = [t for t, n in zip(tips3, names3) if n == 'fold2_grasp'][-1]
        lay = [t for t, n in zip(tips3, names3) if n == 'fold2_lay'][-1]
        self.assertAlmostEqual(grasp['left'][0], 0, delta=1)
        self.assertAlmostEqual(lay['left'][0], -150 + rt.GRASP, delta=1)
        np.testing.assert_allclose(rt.fk('left', plan3[-1][:6]), rt.START['left'], atol=0.5)

    def test_fold1_lift_then_fold2(self):
        q0 = rt.start_q()
        tips0 = {a: (*rt.START[a], rt.START_GRIP, rt.START_PITCH) for a in rt.ARMS}
        g = self.towel(cx=-10, near=95)
        keys = rt.fold1_lift_keys(g, rt.gen.MAT) + rt.home_keys()
        plan, names, tips = rt.plan_cart(keys, tips0, {'left': list(q0[0:5]), 'right': list(q0[6:11])})
        self.check(plan)
        self.assertGreater(rt.arm_gap(plan), 25)
        grasp = [t for t, n in zip(tips, names) if n == 'fold1_grasp'][-1]
        self.assertAlmostEqual(grasp['left'][1], 95 + 150, delta=1)
        strip = self.towel(cx=-10, near=95, d=150)
        k2 = rt.fold2_keys(strip, rt.gen.MAT, 'near') + rt.home_keys()
        plan2, names2, tips2 = rt.plan_cart(k2, tips0, {'left': list(plan[-1][0:5]), 'right': list(plan[-1][6:11])})
        self.check(plan2)
        self.assertGreater(rt.arm_gap(plan2), 25)
        g2 = [t for t, n in zip(tips2, names2) if n == 'fold2_grasp'][-1]
        self.assertAlmostEqual(g2['left'][1], 95 + rt.FOLD2_FROM_NEAR_CREASE, delta=1)

    def test_edge_y(self):
        g = self.towel(cx=0, near=120)
        self.assertAlmostEqual(rt.edge_y(g['outline'], -100, 'near'), 120, places=3)
        self.assertAlmostEqual(rt.edge_y(g['outline'], -100, 'far'), 420, places=3)

    def test_judge(self):
        before = {'width': 300, 'depth': 300}
        self.assertTrue(rt.judge(before, {'width': 290, 'depth': 160, 'area': 290 * 160 * 0.95}, folds=1)['success'])
        self.assertFalse(rt.judge(before, {'width': 290, 'depth': 280, 'area': 290 * 280}, folds=1)['success'])
        self.assertTrue(rt.judge(before, {'width': 160, 'depth': 165, 'area': 160 * 165 * 0.9})['success'])
        self.assertFalse(rt.judge(before, {'width': 290, 'depth': 160, 'area': 290 * 160})['success'])
        self.assertFalse(rt.judge(before, None)['success'])


class DemoCorrection(unittest.TestCase):
    def demo(self, open_first=True):
        """접근 10프레임 -> 쥔 채 30프레임 동안 두 손끝이 각 20 mm 벌어지며 올라감 -> 놓음 10프레임."""
        rows, prev = [], None
        for i in range(50):
            if i < 10:
                dx, z, g = 0.0, 10.0, (0.65 if open_first else -0.19)
            elif i < 40:
                dx, z, g = 20 * (i - 10) / 29, 10 + 60 * (i - 10) / 29, -0.19
            else:
                dx, z, g = 20.0, 70.0, 0.65
            ql = gen.solve('left', -120 - dx, 250, z, 45, None if prev is None else prev[0])
            qr = gen.solve('right', 120 + dx, 250, z, 45, None if prev is None else prev[1])
            prev = (ql, qr)
            rows.append(ql + [g] + qr + [g])
        return np.array(rows)

    def gap(self, acts, i):
        left, right = fs.tips(acts)
        return float(np.hypot(*(right[i] - left[i])[:2]))

    def test_spread_is_held_at_grasp_distance(self):
        acts = self.demo()
        new, info = fs.fix_episode(acts, acts)
        self.assertEqual(info['segments'], 1)
        self.assertAlmostEqual(self.gap(acts, 39), 280, delta=0.5)
        self.assertAlmostEqual(self.gap(new, 39), 240, delta=0.5)
        left0, _ = fs.tips(acts)
        left1, _ = fs.tips(new)
        self.assertAlmostEqual(left1[39][2], left0[39][2], places=6)          # 높이는 그대로
        np.testing.assert_allclose(new[:10], acts[:10])                         # 쥐기 전은 그대로
        np.testing.assert_allclose(new[-1], acts[-1])                           # 보정이 0으로 돌아온다
        np.testing.assert_allclose(np.delete(new, [0, 6], axis=1), np.delete(acts, [0, 6], axis=1))

    def test_arm_that_approaches_closed_is_not_holding(self):
        acts = self.demo(open_first=False)
        new, info = fs.fix_episode(acts, acts)
        self.assertEqual(info['frames'], 0)
        np.testing.assert_allclose(new, acts)

    def test_max_z_max_dq_and_max_seg_frames(self):
        acts = self.demo()
        left0, _ = fs.tips(acts)
        new_z, _ = fs.fix_episode(acts, acts, max_dq=0.03, max_z=40.0, max_seg_frames=20)
        self.assertLessEqual(float(np.abs(new_z[:, 0] - acts[:, 0]).max()), 0.03 + 1e-12)
        self.assertLessEqual(float(np.abs(new_z[:, 6] - acts[:, 6]).max()), 0.03 + 1e-12)
        cut_i = int(np.argmax(left0[:, 2] > 40.0))
        self.assertGreater(float(np.abs(new_z[cut_i - 1, 0] - acts[cut_i - 1, 0])), 1e-4)
        np.testing.assert_allclose(new_z[-1], acts[-1])

        new_seg, info_seg = fs.fix_episode(acts, acts, max_seg_frames=5)
        self.assertLessEqual(info_seg['frames'], 5 + fs.TAPER)
        np.testing.assert_allclose(new_seg[-1], acts[-1])

    def test_left_min_open_boosts_only_pre_grasp_open_frames(self):
        acts = self.demo()
        acts[:10, 5] = 0.25
        acts[40:, 5] = 0.25
        target_rad = math.radians(32.0)
        new, info = fs.fix_episode(acts, acts, left_min_open_rad=target_rad)
        self.assertTrue(info['left_open_boosted'])
        self.assertAlmostEqual(float(new[:10, 5].max()), target_rad, places=6)
        self.assertEqual(float(new[0, 5]), float(acts[0, 5]))
        closed_mask = acts[:, 5] <= 0.0
        self.assertTrue(np.array_equal(new[closed_mask, 5], acts[closed_mask, 5]))
        self.assertTrue(np.array_equal(new[40:, 5], acts[40:, 5]))

    def test_left_outward_shifts_tip_outward_around_grasp(self):
        rows, prev = [], None
        for i in range(80):
            g = -0.19 if 40 <= i < 65 else 0.65
            ql = gen.solve('left', -120.0, 250.0, 20.0, 45.0, None if prev is None else prev[0])
            qr = gen.solve('right', 120.0, 250.0, 20.0, 45.0, None if prev is None else prev[1])
            prev = (ql, qr)
            rows.append(ql + [g] + qr + [g])
        acts = np.array(rows)
        new, info = fs.fix_episode(acts, acts, left_outward_rad=0.05)
        self.assertAlmostEqual(info['left_outward_deg'], math.degrees(0.05), places=6)
        self.assertAlmostEqual(float(new[0, 0]), float(acts[0, 0]), places=12)
        self.assertAlmostEqual(float(new[-1, 0]), float(acts[-1, 0]), places=12)
        self.assertAlmostEqual(float(new[40, 0]), float(acts[40, 0] + 0.05), places=12)
        left0, _ = fs.tips(acts)
        left1, _ = fs.tips(new)
        self.assertLess(float(left1[40, 0]), float(left0[40, 0]) - 5.0)

    def test_clip_bounds_follow_joint_order(self):
        limits = {'joint1': [-1.5, 1.5], 'joint2': [-1.81, 1.6], 'joint3': [-1.5, 1.6], 'joint4': [-3, 3],
                  'joint5': [-3, 3], 'gripper_joint_1': [-0.25, 1.1]}
        lo, hi = clip_actions.bounds(limits, 0.01)
        self.assertEqual(len(lo), 12)
        self.assertAlmostEqual(lo[1], -1.80)
        self.assertAlmostEqual(lo[5], -0.24)
        self.assertAlmostEqual(lo[11], -0.24)
        self.assertAlmostEqual(hi[7], 1.59)


class Calibration(unittest.TestCase):
    def test_fit_camera_recovers_plane(self):
        P = camera()
        off = {'left': np.array([0.02, 0.03, 0.01]), 'right': np.array([0.02, 0.03, -0.01])}
        rng = np.random.default_rng(0)
        rows = []
        for arm in rt.ARMS:
            for x, y in rt.CALIB_POINTS[arm]:
                for z, p in rt.CALIB3D_POSES:
                    q = gen.solve(arm, x, y, z, p, None)
                    u = rt.project(P, rt.marker_world(arm, q, off[arm]))[0] + rng.normal(0, 0.5, 2)
                    rows.append({'arm': arm, 'q': q, 'px': list(u)})
        P2, off2, res = rt.fit_camera(rows)
        self.assertLess(res.mean(), 1.0)
        H, Ht = rt.plane_h(P2, 0), rt.plane_h(P, 0)
        pts = np.array([[0, 200], [-150, 350], [150, 100]])
        np.testing.assert_allclose(rt.to_mm(H, rt.to_px(Ht, pts)), pts, atol=2.0)


@unittest.skipUnless(HAVE_CV2, 'OpenCV 없음')
class Vision(unittest.TestCase):
    def test_cloth_geometry_on_drawn_towel(self):
        import cv2
        P = camera()
        H = rt.plane_h(P, 0)
        img = np.full((480, 640, 3), 60, np.uint8)
        corners = np.array([[-150, 120], [150, 120], [150, 420], [-150, 420]], float)
        cv2.fillPoly(img, [rt.to_px(H, corners).astype(np.int32)], (235, 225, 220))
        g = rt.cloth_geometry(img, H)
        self.assertAlmostEqual(g['width'], 300, delta=6)
        self.assertAlmostEqual(g['depth'], 300, delta=6)
        self.assertAlmostEqual(g['near'], 120, delta=4)
        self.assertLess(abs(g['angle']), 2)


if __name__ == '__main__':
    unittest.main()
