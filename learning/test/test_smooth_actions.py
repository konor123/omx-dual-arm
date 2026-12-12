"""learning/smooth_actions.py 및 learning/offline_eval.py 의 순수 로직 단위 시험."""

import math
import os
import sys
import unittest

import numpy as np

LEARNING = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if LEARNING not in sys.path:
    sys.path.insert(0, LEARNING)

import make_towel300_dataset as gen  # noqa: E402
import offline_eval  # noqa: E402
import smooth_actions as sa  # noqa: E402


class ButterAndSavgolTest(unittest.TestCase):

    def test_butter2_zero_phase_and_linear_preservation(self):
        t = np.linspace(-2.0, 2.0, 101)
        pulse = np.exp(-0.5 * (t / 0.35) ** 2)
        out_pulse = sa.butter2_filtfilt(pulse, cutoff_hz=2.5, fps=15.0)
        self.assertEqual(int(np.argmax(out_pulse)), 50)  # 영위상: 피크 위치 불변

        const = np.full((40, 3), 1.25)
        np.testing.assert_allclose(sa.butter2_filtfilt(const, 2.5, 15.0), const, atol=1e-10)

        ramp = np.linspace(-1.0, 2.0, 60)[:, None] * np.array([[1.0, -0.5]])
        got_ramp = sa.butter2_filtfilt(ramp, 2.5, 15.0)
        np.testing.assert_allclose(got_ramp, ramp, atol=1e-4)
        np.testing.assert_allclose(got_ramp[10:-10], ramp[10:-10], atol=1e-6)

    def test_butter2_reduces_high_frequency_noise(self):
        fps = 15.0
        n = 150
        t = np.arange(n) / fps
        clean = 0.6 * np.sin(2.0 * np.pi * 0.4 * t)
        rng = np.random.default_rng(7)
        noisy = clean + 0.04 * rng.normal(size=n) + 0.03 * np.sin(2.0 * np.pi * 5.0 * t)
        smoothed = sa.butter2_filtfilt(noisy, cutoff_hz=2.5, fps=fps)

        acc_before = float(np.abs(np.diff(noisy, n=2)).mean() * fps ** 2)
        acc_after = float(np.abs(np.diff(smoothed, n=2)).mean() * fps ** 2)
        jerk_before = float(np.abs(np.diff(noisy, n=3)).mean() * fps ** 3)
        jerk_after = float(np.abs(np.diff(smoothed, n=3)).mean() * fps ** 3)

        self.assertLess(acc_after, acc_before * 0.6)
        self.assertLess(jerk_after, jerk_before * 0.4)

    def test_butter2_short_and_invalid_inputs(self):
        short = np.array([[0.1, 0.2], [0.3, 0.4], [0.5, 0.6]])
        np.testing.assert_allclose(sa.butter2_filtfilt(short, 2.5, 15.0), short)
        with self.assertRaises(ValueError):
            sa.butter2_filtfilt(short, cutoff_hz=0.0, fps=15.0)
        with self.assertRaises(ValueError):
            sa.butter2_filtfilt(short, cutoff_hz=7.5, fps=15.0)
        with self.assertRaises(ValueError):
            sa.butter2_filtfilt(short, cutoff_hz=2.0, fps=0.0)

    def test_savgol_preserves_quadratic_and_smooths_noise(self):
        x = np.linspace(-1.0, 1.0, 41)
        quad = (0.8 * x ** 2 - 0.3 * x + 0.2)[:, None]
        np.testing.assert_allclose(sa.savgol_smooth(quad, window=7, poly=3), quad, atol=1e-10)

        rng = np.random.default_rng(3)
        noisy = quad + 0.05 * rng.normal(size=quad.shape)
        sm = sa.savgol_smooth(noisy, window=7, poly=3)
        self.assertLess(float(np.abs(np.diff(sm, n=2, axis=0)).mean()),
                        float(np.abs(np.diff(noisy, n=2, axis=0)).mean()))

        tiny = np.array([1.0, 2.0, 3.0])
        np.testing.assert_allclose(sa.savgol_smooth(tiny, window=7, poly=3), tiny)
        with self.assertRaises(ValueError):
            sa.savgol_smooth(quad, window=6, poly=2)
        with self.assertRaises(ValueError):
            sa.savgol_smooth(quad, window=5, poly=5)


class EpisodeAndMetricsTest(unittest.TestCase):

    def _make_demo(self, seed=0):
        fps = 15.0
        n = 90
        t = np.arange(n) / fps
        rng = np.random.default_rng(seed)
        acts = np.zeros((n, 12), dtype=np.float64)
        for i in range(n):
            z = 60.0 - 50.0 * math.sin(min(math.pi, i / 25.0 * math.pi)) if i < 30 else 10.0 + i * 0.4
            ql = gen.solve('left', -120.0, 240.0, max(5.0, z), 60.0, None)
            qr = gen.solve('right', 120.0, 240.0, max(5.0, z), 60.0, None)
            g = 0.6 if i < 25 or i > 65 else -0.19
            acts[i] = ql + [g] + qr + [g]
        acts[:, list(sa.ARM_COLS)] += 0.025 * rng.normal(size=(n, len(sa.ARM_COLS)))
        return acts, fps

    def test_smooth_episode_keeps_grippers_exact_and_clips_arms(self):
        acts, fps = self._make_demo()
        lo = np.full(12, -2.0)
        hi = np.full(12, 2.0)
        hi[0] = 0.05  # 왼팔 1번 관절 상한을 좁혀 자르기 확인

        for method in ('butter', 'savgol'):
            with self.subTest(method=method):
                sm = sa.smooth_episode(acts, fps, method=method, bounds_pair=(lo, hi))
                self.assertTrue(np.array_equal(sm[:, list(sa.GRIPPER_COLS)], acts[:, list(sa.GRIPPER_COLS)]))
                self.assertLessEqual(float(sm[:, 0].max()), 0.05 + 1e-12)
                self.assertGreater(float(np.abs(sm[:, 1] - acts[:, 1]).max()), 1e-4)

    def test_motion_metrics_respects_episode_boundaries(self):
        ep0 = np.zeros((20, 12), dtype=np.float64)
        ep1 = np.ones((20, 12), dtype=np.float64) * 1.2
        acts = np.vstack([ep0, ep1])
        episodes = np.array([0] * 20 + [1] * 20)
        m = sa.motion_metrics(acts, episodes, 15.0)
        self.assertAlmostEqual(m['vel_max_rad_s'], 0.0)
        self.assertAlmostEqual(m['acc_max_rad_s2'], 0.0)
        self.assertAlmostEqual(m['jerk_max_rad_s3'], 0.0)

    def test_compare_metrics_and_offline_eval_smoothness(self):
        acts0, fps = self._make_demo(seed=1)
        acts1, _ = self._make_demo(seed=2)
        before = np.vstack([acts0, acts1])
        episodes = np.array([0] * len(acts0) + [1] * len(acts1))
        after = np.vstack([
            sa.smooth_episode(acts0, fps, method='butter', cutoff_hz=2.5),
            sa.smooth_episode(acts1, fps, method='butter', cutoff_hz=2.5),
        ])
        rep = sa.compare_metrics(before, after, episodes, fps)
        self.assertEqual(rep['gripper_max_diff_rad'], 0.0)
        self.assertGreater(rep['reduction_pct']['acc_mean_pct'], 30.0)
        self.assertGreater(rep['reduction_pct']['jerk_mean_pct'], 50.0)
        self.assertGreater(rep['grasp_tip_z_diff_mm']['samples'], 0)

        oe = offline_eval.smoothness_comparison(after, before, episodes, fps)
        self.assertIn('pred', oe)
        self.assertIn('demo', oe)
        self.assertLess(oe['pred']['acc_mean_rad_s2'], oe['demo']['acc_mean_rad_s2'])


if __name__ == '__main__':
    unittest.main()
